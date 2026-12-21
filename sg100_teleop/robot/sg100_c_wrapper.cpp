// C ABI bridge for the SG100 SDK (SG100_SDK_Publish).
//
// The integration uses the vendor's native RS485 ACTIVE mode end to end:
// one SG100Device owns the serial port, its CommScheduler drives the
// 10 ms realtime exchange, and control/status flow exclusively through the
// public C++ API:
//
//   connect            validate v3 RIGHT map + SetConfig + Init +
//                      RegisterHandStatusCallback/RegisterErrorCallback +
//                      Start()            (scheduler thread starts)
//   set_hand_control   Hand_Control_t (id=i+1, per-joint mode/gains,
//                      user DEG)
//                      -> SG100Device::SetHandControl
//                      (RS485: updates cached_control_; the scheduler
//                      encodes clamp+map+deg->rad and sends 0x05 at 100 Hz)
//   query_palm_mode    PalmRuntimeModeGetStatus + GetPalmRuntimeModeStatus
//   switch_to_realtime SG100Device::SwitchToRealtimeMode (paused palm only)
//                      (0x25 -> 0xA5 ACK -> scheduler restart)
//   request_status     SG100Device::RequestHandStatus (0x26 query)
//   poll_status        latest callback snapshot + sequence
//
// There is deliberately NO raw protocol, CRC, framing, or
// transport code here: those were workarounds for the previous
// CANFD-passive architecture and are not part of the new backend.
//
// Public position semantics (docs/Realtime_Performance_Analysis.md 2.2,
// docs/SG100_SDK_User_Guide.md 6.2): every public position API and the
// SDK docs call callback position USER DEGREES.  Real N1 proved that while
// joints report MODE_NULL this is only a numeric inverse-map/rad-to-deg
// rendering of a raw/accumulated-like coordinate.  Vendor guidance says
// MODE_JOINT_POSITION feedback has joint-angle semantics; hardware
// verification is pending, so the wrapper preserves every returned mode.

#include "sg100_device.h"
#include "sg100_angle_map.h"
#include "sg100_types.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <mutex>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {

std::mutex g_device_mutex;
SG100Device* g_device = nullptr;
bool g_started = false;

struct StatusSnapshot {
    double callback_position[JOINT_COUNT]{};
    double current[JOINT_COUNT]{};
    uint8_t mode[JOINT_COUNT]{};
    uint64_t received_monotonic_ns = 0;
    uint64_t sequence = 0;
    bool valid = false;
};

std::mutex g_status_mutex;
StatusSnapshot g_latest;
std::atomic<uint64_t> g_error_frames{0};
std::atomic<uint64_t> g_hand_status_callbacks{0};
std::atomic<uint64_t> g_hand_control_calls{0};
std::atomic<uint64_t> g_switch_to_realtime_calls{0};
std::atomic<uint64_t> g_zero_status_queries{0};
std::atomic<uint64_t> g_crc_error_count{0};
std::mutex g_crc_timestamp_mutex;
std::vector<uint64_t> g_crc_error_timestamps;
struct SDKErrorEvent {
    uint64_t sequence;
    uint64_t received_monotonic_ns;
    uint8_t source_address;
    uint8_t result;
};
std::mutex g_error_mutex;
std::vector<SDKErrorEvent> g_error_events;
std::string g_last_error_console_line;

#ifdef _WIN32
std::atomic<bool> g_use_tick_count64{false};
#endif

uint64_t monotonic_ns_now() {
#ifdef _WIN32
    // Match the Python watchdog's clock at the callback, including error
    // and CRC timestamps. Older CPython uses GetTickCount64, newer uses QPC.
    if (g_use_tick_count64.load()) return GetTickCount64() * 1000000ULL;
#endif
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
}

// The vendor RS485 adapter validates receive CRC internally and only exposes
// a diagnostic line on std::cout.  Observe that existing output without
// touching framing, retry, or the adapter callback path.  A bounded timestamp
// ring is sufficient for active-motion telemetry and cannot grow forever.
void observe_sdk_console_line(const std::string& line) {
    if (line.find("Error response: cmd=") != std::string::npos) {
        std::lock_guard<std::mutex> lock(g_error_mutex);
        g_last_error_console_line = line.substr(0, 4096);
    }
    if (line.find("[RS485Adapter] CRC error: recv=0x") == std::string::npos) {
        return;
    }
    const uint64_t now_ns = monotonic_ns_now();
    ++g_crc_error_count;
    std::lock_guard<std::mutex> lock(g_crc_timestamp_mutex);
    if (g_crc_error_timestamps.size() == 64) {
        g_crc_error_timestamps.erase(g_crc_error_timestamps.begin());
    }
    g_crc_error_timestamps.push_back(now_ns);
}

class CRCObservingStreamBuf final : public std::streambuf {
public:
    explicit CRCObservingStreamBuf(std::streambuf* destination)
        : destination_(destination) {}

protected:
    int_type overflow(int_type ch) override {
        if (traits_type::eq_int_type(ch, traits_type::eof())) {
            return traits_type::not_eof(ch);
        }
        const char value = traits_type::to_char_type(ch);
        std::lock_guard<std::mutex> lock(mutex_);
        if (destination_->sputc(value) == traits_type::eof()) {
            return traits_type::eof();
        }
        consume(value);
        return ch;
    }

    std::streamsize xsputn(const char* data, std::streamsize count) override {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::streamsize written = destination_->sputn(data, count);
        for (std::streamsize i = 0; i < written; ++i) {
            consume(data[i]);
        }
        return written;
    }

    int sync() override {
        std::lock_guard<std::mutex> lock(mutex_);
        return destination_->pubsync();
    }

private:
    void consume(char value) {
        if (value == '\n') {
            observe_sdk_console_line(line_);
            line_.clear();
        } else if (line_.size() < 4096) {
            line_.push_back(value);
        } else {
            line_.clear();
        }
    }

    std::streambuf* destination_;
    std::mutex mutex_;
    std::string line_;
};

std::streambuf* g_original_cout_buffer = nullptr;
CRCObservingStreamBuf* g_crc_observing_buffer = nullptr;

void install_crc_telemetry() {
    if (g_crc_observing_buffer != nullptr) {
        return;
    }
    g_original_cout_buffer = std::cout.rdbuf();
    g_crc_observing_buffer = new CRCObservingStreamBuf(g_original_cout_buffer);
    std::cout.rdbuf(g_crc_observing_buffer);
}

void uninstall_crc_telemetry() {
    if (g_crc_observing_buffer == nullptr) {
        return;
    }
    std::cout.rdbuf(g_original_cout_buffer);
    delete g_crc_observing_buffer;
    g_crc_observing_buffer = nullptr;
    g_original_cout_buffer = nullptr;
}

// Invoked on the SDK communication thread.  Copy the snapshot and return.
void on_hand_status(const Hand_Status_t& status) {
    std::lock_guard<std::mutex> lock(g_status_mutex);
    for (int i = 0; i < JOINT_COUNT; ++i) {
        const uint8_t id = status.joints[i].id;
        if (id < 1 || id > JOINT_COUNT) {
            return;  // malformed frame: drop the whole snapshot
        }
        g_latest.callback_position[id - 1] =
            static_cast<double>(status.joints[i].position);
        g_latest.current[id - 1] = static_cast<double>(
            SG100_Quant::decodeCurQ(status.joints[i].cur_q));
        g_latest.mode[id - 1] = status.joints[i].mode;
    }
    g_latest.received_monotonic_ns = monotonic_ns_now();
    ++g_latest.sequence;
    g_latest.valid = true;
    ++g_hand_status_callbacks;
}

void on_error(uint8_t source_address, uint8_t result) {
    const uint64_t now_ns = monotonic_ns_now();
    std::lock_guard<std::mutex> lock(g_error_mutex);
    const uint64_t sequence = ++g_error_frames;
    if (g_error_events.size() == 64) {
        g_error_events.erase(g_error_events.begin());
    }
    g_error_events.push_back({sequence, now_ns, source_address, result});
}

// Build the whole-hand control frame exactly as the vendor examples do.
// Every field is supplied per joint because the active micro-motion safety
// harness must keep ten MODE7 joints at zero output while enabling exactly
// one MODE7 position loop.  This still produces one Hand_Control_t and one
// SG100Device::SetHandControl call; no sender or protocol path is added.
Hand_Control_t build_hand_control(const float* positions_deg,
                                  const uint8_t* modes,
                                  const uint16_t* p, const uint16_t* i,
                                  const uint16_t* d,
                                  const uint16_t* output_limits) {
    Hand_Control_t control{};
    for (int j = 0; j < JOINT_COUNT; ++j) {
        control.joints[j].id = static_cast<uint8_t>(j + 1);
        control.joints[j].mode = modes[j];
        control.joints[j].position = positions_deg[j];
        control.joints[j].p = p[j];
        control.joints[j].i = i[j];
        control.joints[j].d = d[j];
        control.joints[j].output_limit = output_limits[j];
    }
    return control;
}

// No transport: require the explicit v3 file AND verify that the SDK's
// runtime search chooses the same RIGHT parameters (never a legacy map).
bool load_v3_right_map(const std::string& directory,
                       SG100AngleMapParams& parameters) {
    SG100AngleMapParams expected{};
    const auto file = LoadJointAngleMapFile(
        directory + "/joint_angle_map_v3.0.json",
        SG100AngleMapHand::RIGHT, expected);
    if (!file.success || file.source != SG100AngleMapSource::V3) return false;
    const auto runtime = LoadJointAngleMapFromSearchDir(
        directory, SG100AngleMapHand::RIGHT, parameters);
    if (!runtime.success || runtime.source != SG100AngleMapSource::V3 ||
        runtime.hand != SG100AngleMapHand::RIGHT) return false;
    for (int j = 0; j < JOINT_COUNT; ++j) {
        const auto& a = expected[j];
        const auto& b = parameters[j];
        if (a.a != b.a || a.b != b.b || a.min_angle != b.min_angle ||
            a.max_angle != b.max_angle) return false;
    }
    return true;
}

}  // namespace

extern "C" {

// -- lifecycle ---------------------------------------------------------------

#ifdef _WIN32
void sg100_use_tick_count64(int enabled) {
    g_use_tick_count64.store(enabled != 0);
}
#endif

// Read the vendor-selected v3 RIGHT map without opening a serial port.
// Also serves as the ABI marker for the v3-pinned production bridge.
int sg100_load_angle_map_v3(const char* config_dir, double* parameters_out,
                           int count) {
    if (!config_dir || !config_dir[0] || !parameters_out ||
        count != JOINT_COUNT) return 0;
    SG100AngleMapParams parameters{};
    if (!load_v3_right_map(config_dir, parameters)) return 0;
    for (int j = 0; j < JOINT_COUNT; ++j) {
        parameters_out[4 * j] = parameters[j].a;
        parameters_out[4 * j + 1] = parameters[j].b;
        parameters_out[4 * j + 2] = parameters[j].min_angle;
        parameters_out[4 * j + 3] = parameters[j].max_angle;
    }
    return 1;
}

// Open the vendor RS485 active transport only after v3/R validation.
// Returns 0 on success, negative vendor/connect error otherwise.
int sg100_connect(const char* port, int baudrate, const char* config_dir) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (g_device || !port || baudrate <= 0) {
        return -1;
    }
    SG100AngleMapParams parameters{};
    if (!config_dir || !config_dir[0] ||
        !load_v3_right_map(config_dir, parameters)) return -4;
    {
        std::lock_guard<std::mutex> status_lock(g_status_mutex);
        g_latest = StatusSnapshot{};
    }
    {
        std::lock_guard<std::mutex> error_lock(g_error_mutex);
        g_error_frames.store(0);
        g_error_events.clear();
        g_last_error_console_line.clear();
    }
    g_hand_status_callbacks.store(0);
    g_hand_control_calls.store(0);
    g_switch_to_realtime_calls.store(0);
    g_crc_error_count.store(0);
    {
        std::lock_guard<std::mutex> crc_lock(g_crc_timestamp_mutex);
        g_crc_error_timestamps.clear();
    }
    install_crc_telemetry();

    g_device = new SG100Device("VPT_SG100");
    g_device->SetConfigSearchDir(std::string(config_dir));
    if (!g_device->SetAngleMapHand(SG100AngleMapHand::RIGHT) ||
        !g_device->ValidateAngleMap() ||
        g_device->GetAngleMapStatus().source != SG100AngleMapSource::V3) {
        delete g_device;
        g_device = nullptr;
        uninstall_crc_telemetry();
        return -4;
    }
    SG100Config config;
    config.port = std::string(port);
    config.baudrate = static_cast<unsigned long>(baudrate);
    config.databyte = 8;
    config.parity = 0;
    config.stopbyte = 1;
    config.flowcontrol = 0;
    config.timeout_ms = 100;
    if (!g_device->SetConfig(config) || !g_device->Init()) {
        delete g_device;
        g_device = nullptr;
        uninstall_crc_telemetry();
        return -2;
    }
    // A static C++ function is copied into the SDK's std::function; it has
    // no Python/GIL lifetime and stays valid until device destruction.
    g_device->RegisterHandStatusCallback(on_hand_status);
    g_device->RegisterErrorCallback(on_error);
    if (!g_device->Start()) {
        delete g_device;
        g_device = nullptr;
        uninstall_crc_telemetry();
        return -3;
    }
    g_started = true;
    return 0;
}

int sg100_disconnect(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device) {
        return 0;
    }
    g_device->Stop();  // joins the scheduler thread, closes the adapter
    delete g_device;
    g_device = nullptr;
    g_started = false;
    uninstall_crc_telemetry();
    return 0;
}

int sg100_is_connected(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    return g_device && g_device->IsRunning() && g_device->IsSerialOpen()
        ? 1
        : 0;
}

// -- feedback ----------------------------------------------------------------

// Copy the newest callback snapshot.  Returns its sequence number, or 0
// when no hand status has been received yet.  Sequence changes are the
// freshness signal: same value means the cache did not refresh.
uint64_t sg100_poll_status(double* callback_position_out, double* current_out,
                           uint8_t* mode_out, uint64_t* recv_ns_out) {
    std::lock_guard<std::mutex> lock(g_status_mutex);
    if (!g_latest.valid || !callback_position_out || !current_out ||
        !mode_out || !recv_ns_out) {
        return 0;
    }
    std::memcpy(callback_position_out, g_latest.callback_position,
                sizeof(g_latest.callback_position));
    std::memcpy(current_out, g_latest.current, sizeof(g_latest.current));
    std::memcpy(mode_out, g_latest.mode, sizeof(g_latest.mode));
    *recv_ns_out = g_latest.received_monotonic_ns;
    return g_latest.sequence;
}

// Vendor GetStatusRecvCount: increments on every palm status frame; a
// communication-health signal that does not depend on our snapshot.
uint32_t sg100_status_recv_count(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    return g_device ? g_device->GetStatusRecvCount() : 0;
}

// Queue an explicit whole-hand status query (0x26).  In RS485 active mode
// the scheduler delivers it; the response reaches the callback snapshot.
int sg100_request_hand_status(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started) {
        return 0;
    }
    return g_device->RequestHandStatus() ? 1 : 0;
}

// -- control -----------------------------------------------------------------

// Whole-hand realtime control through the vendor production API.
// positions_deg: 11 USER-DEGREE values; modes: 11 CtrlMode_e bytes
// (1=MODE_POSITION, 7=MODE_JOINT_POSITION, 0=MODE_NULL); p/i/d and
// output_limits are 11 pre-quantized u16 values
// (SG100_Quant::encodePid/encodeOutLim).
// RS485 semantics: updates cached_control_ and returns; the 10 ms
// scheduler encodes and transmits.  Returns 1 when accepted.
int sg100_set_hand_control(const float* positions_deg,
                           const uint8_t* modes,
                           const uint16_t* p, const uint16_t* i,
                           const uint16_t* d,
                           const uint16_t* output_limits,
                           int count) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started || !positions_deg || !modes || !p || !i ||
        !d || !output_limits || count != JOINT_COUNT) {
        return 0;
    }
    for (int j = 0; j < JOINT_COUNT; ++j) {
        if (!std::isfinite(positions_deg[j])) {
            return 0;
        }
    }
    const Hand_Control_t control = build_hand_control(
        positions_deg, modes, p, i, d, output_limits);
    ++g_hand_control_calls;
    return g_device->SetHandControl(control) ? 1 : 0;
}

// Follow the vendor's realtime_joint_control_example at connection startup.
// GetWorkMode() alone is a host default, not proof of a palm response.
int sg100_query_palm_mode(uint8_t* out, int capacity) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started || !out || capacity < 4) return 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (!g_device->PalmRuntimeModeGetStatus()) continue;
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(250);
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            Palm_Runtime_Mode_Status_t status{};
            if (g_device->GetPalmRuntimeModeStatus(status)) {
                out[0] = status.mode;
                out[1] = status.realtime_enabled;
                out[2] = status.fake_pc_enabled;
                out[3] = status.uart_link_enabled;
                return 1;
            }
        } while (std::chrono::steady_clock::now() < deadline);
    }
    return 0;
}

// Vendor realtime mode entry: stops the scheduler, flushes the passthrough
// queue, sends 0x25, waits for the 0xA5 ACK and the status flow to resume,
// then restarts the scheduler.  The scheduler restart re-transmits
// cached_control_ at 100 Hz, so callers must seed the cache (typically
// MODE_NULL) BEFORE switching — that closes the zero-target window.
int sg100_switch_to_realtime_mode(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started) {
        return 0;
    }
    ++g_switch_to_realtime_calls;
    return g_device->SwitchToRealtimeMode() ? 1 : 0;
}

// Host work mode mirror (0=REALTIME, 1=PASSTHROUGH).  Diagnostics only:
// the vendor rewrites it from every 0x27 response, so it reflects the palm
// state, not a send capability.
int sg100_get_work_mode(void) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device) {
        return -1;
    }
    return static_cast<int>(g_device->GetWorkMode());
}

// -- diagnostics -------------------------------------------------------------
uint64_t sg100_error_frames(void) {
    return g_error_frames.load();
}
// Read-only, bounded callback history. Four uint64 values per event avoid
// exposing compiler-dependent struct padding across the C ABI.
int sg100_copy_error_events(uint64_t* out, int capacity) {
    if (!out || capacity <= 0) return 0;
    std::lock_guard<std::mutex> lock(g_error_mutex);
    const int count = std::min(capacity, static_cast<int>(g_error_events.size()));
    const size_t start = g_error_events.size() - count;
    for (int i = 0; i < count; ++i) {
        const auto& event = g_error_events[start + static_cast<size_t>(i)];
        out[4 * i] = event.sequence;
        out[4 * i + 1] = event.received_monotonic_ns;
        out[4 * i + 2] = event.source_address;
        out[4 * i + 3] = event.result;
    }
    return count;
}
int sg100_copy_last_error_console_line(char* out, int capacity) {
    if (!out || capacity <= 0) return 0;
    std::lock_guard<std::mutex> lock(g_error_mutex);
    const size_t count = std::min(g_last_error_console_line.size(),
                                  static_cast<size_t>(capacity - 1));
    std::memcpy(out, g_last_error_console_line.data(), count);
    out[count] = '\0';
    return static_cast<int>(count);
}
uint64_t sg100_hand_status_callbacks(void) {
    return g_hand_status_callbacks.load();
}
uint64_t sg100_hand_control_calls(void) {
    return g_hand_control_calls.load();
}
uint64_t sg100_switch_to_realtime_calls(void) {
    return g_switch_to_realtime_calls.load();
}
uint64_t sg100_crc_error_count(void) {
    return g_crc_error_count.load();
}
int sg100_copy_crc_error_timestamps(uint64_t* out, int capacity) {
    if (!out || capacity <= 0) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(g_crc_timestamp_mutex);
    const int count = std::min(
        capacity, static_cast<int>(g_crc_error_timestamps.size()));
    const size_t start = g_crc_error_timestamps.size() - count;
    for (int i = 0; i < count; ++i) {
        out[i] = g_crc_error_timestamps[start + static_cast<size_t>(i)];
    }
    return count;
}

// Offline hook for regression tests of the exact SDK diagnostic matcher.
void sg100_test_observe_console_line(const char* line) {
    if (line) {
        observe_sdk_console_line(std::string(line));
    }
}
// Offline callback injection: no device, serial operation or control command.
void sg100_test_observe_error(uint8_t source_address, uint8_t result) {
    on_error(source_address, result);
}

// -- read-only joint zero / calibration status -------------------------------
//
// Zero-relevant READ-ONLY sources in the SDK (no write, no homing):
//   RuntimeStatusFrame_t  (CMD_GET_RUNTIME_STATUS 0x17): runtime_state
//     (JointState_e, incl. JOINT_STATE_HOMING), foc_ready, runtime_fault,
//     calibration_flags, target_* — cached via GetJointRuntimeStatus.
//   ParamCalibrationGroup_t (CMD_PARAM_READ_CALIB 0x14): joint_zero_rad
//     ("关节机械零点角度"), electrical_angle_zero, calibration_flags —
//     cached via GetJointParamCalib.
// CAVEAT: both queries are joint-level PASSTHROUGH commands.  The vendor
// scheduler only drains the passthrough queue in WORK_MODE_PASSTHROUGH,
// so on hardware these require an explicit pause/resume cycle around the
// query.  These exports only queue the query and read the cache; the
// pause/resume orchestration is deliberately NOT automated here.

// Queue one per-joint runtime-status query (delivered only in passthrough
// mode; see caveat above).  Returns 1 when queued.
int sg100_read_runtime_status(uint8_t joint_id) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started || joint_id < 1 || joint_id > JOINT_COUNT) {
        return 0;
    }
    ++g_zero_status_queries;
    return g_device->GetRuntimeStatus(joint_id) ? 1 : 0;
}

// Copy the cached RuntimeStatusFrame_t for one joint.  out must hold
// sizeof(RuntimeStatusFrame_t) bytes; returns 1 when the cache is valid.
int sg100_get_cached_runtime_status(uint8_t joint_id, uint8_t* out,
                                    int capacity) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !out ||
        capacity < static_cast<int>(sizeof(RuntimeStatusFrame_t)) ||
        joint_id < 1 || joint_id > JOINT_COUNT) {
        return 0;
    }
    RuntimeStatusFrame_t frame{};
    if (!g_device->GetJointRuntimeStatus(joint_id, frame)) {
        return 0;
    }
    std::memcpy(out, &frame, sizeof(frame));
    return 1;
}

// Queue one per-joint calibration-parameter READ (joint_zero_rad source;
// passthrough caveat above).  Returns 1 when queued.
int sg100_read_param_calib(uint8_t joint_id) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !g_started || joint_id < 1 || joint_id > JOINT_COUNT) {
        return 0;
    }
    ++g_zero_status_queries;
    return g_device->ReadParamCalib(joint_id) ? 1 : 0;
}

// Copy the cached ParamCalibrationGroup_t for one joint.  Returns 1 when
// the cache is valid.
int sg100_get_cached_param_calib(uint8_t joint_id, uint8_t* out,
                                 int capacity) {
    std::lock_guard<std::mutex> lock(g_device_mutex);
    if (!g_device || !out ||
        capacity < static_cast<int>(sizeof(ParamCalibrationGroup_t)) ||
        joint_id < 1 || joint_id > JOINT_COUNT) {
        return 0;
    }
    ParamCalibrationGroup_t group{};
    if (!g_device->GetJointParamCalib(joint_id, group)) {
        return 0;
    }
    std::memcpy(out, &group, sizeof(group));
    return 1;
}

uint64_t sg100_zero_status_queries(void) {
    return g_zero_status_queries.load();
}

// -- offline ABI/construction verification (no device, no serial) ------------

// Sizes of the vendor structs this integration relies on.  The Python side
// asserts them against the values documented in sg100_types.h so a future
// SDK layout change fails loudly instead of corrupting frames.
int sg100_test_struct_sizes(int* out, int count) {
    static const std::array<int, 6> sizes = {
        static_cast<int>(sizeof(Joint_Control_t)),
        static_cast<int>(sizeof(Joint_Status_t)),
        static_cast<int>(sizeof(Hand_Control_t)),
        static_cast<int>(sizeof(Hand_Status_t)),
        static_cast<int>(sizeof(MotorDown_t)),
        static_cast<int>(sizeof(MotorUp_t)),
    };
    if (!out || count != static_cast<int>(sizes.size())) {
        return 0;
    }
    std::copy(sizes.begin(), sizes.end(), out);
    return 1;
}

// Serialize the exact Hand_Control_t this wrapper would hand to
// SetHandControl, so tests can verify id/mode/position/gain placement
// against the published struct layout without any hardware.
int sg100_test_serialize_hand_control(const float* positions_deg, int count,
                                      uint8_t mode,
                                      uint16_t p, uint16_t i, uint16_t d,
                                      uint16_t output_limit,
                                      uint8_t* out, int capacity) {
    if (!positions_deg || count != JOINT_COUNT || !out ||
        capacity < static_cast<int>(sizeof(Hand_Control_t))) {
        return 0;
    }
    std::array<uint8_t, JOINT_COUNT> modes{};
    std::array<uint16_t, JOINT_COUNT> ps{};
    std::array<uint16_t, JOINT_COUNT> is{};
    std::array<uint16_t, JOINT_COUNT> ds{};
    std::array<uint16_t, JOINT_COUNT> limits{};
    modes.fill(mode);
    ps.fill(p);
    is.fill(i);
    ds.fill(d);
    limits.fill(output_limit);
    const Hand_Control_t control = build_hand_control(
        positions_deg, modes.data(), ps.data(), is.data(), ds.data(),
        limits.data());
    std::memcpy(out, &control, sizeof(control));
    return static_cast<int>(sizeof(control));
}

// Serialize a per-joint Hand_Control_t for offline safety verification.
int sg100_test_serialize_hand_control_per_joint(
        const float* positions_deg, const uint8_t* modes,
        const uint16_t* p, const uint16_t* i, const uint16_t* d,
        const uint16_t* output_limits, int count,
        uint8_t* out, int capacity) {
    if (!positions_deg || !modes || !p || !i || !d || !output_limits ||
        count != JOINT_COUNT || !out ||
        capacity < static_cast<int>(sizeof(Hand_Control_t))) {
        return 0;
    }
    for (int j = 0; j < JOINT_COUNT; ++j) {
        if (!std::isfinite(positions_deg[j])) return 0;
    }
    const Hand_Control_t control = build_hand_control(
        positions_deg, modes, p, i, d, output_limits);
    std::memcpy(out, &control, sizeof(control));
    return static_cast<int>(sizeof(control));
}

}  // extern "C"
