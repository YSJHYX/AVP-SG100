"""G7 ABI, geometry, freshness and direct hardware control without devices."""

import ctypes as ct
from dataclasses import replace
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from sg100_teleop.calibration.io import load_calibration
from sg100_teleop.control.joint_command_filter import JointCommandFilter
from sg100_teleop.hand.canonical_hand import CanonicalHandState
from sg100_teleop.retargeting.sg100_retargeter import DEFAULT_SEMANTICS_PATH, SG100Retargeter
from sg100_teleop.robot.sg100_restricted_avp_backend import SG100RestrictedAVPBackend
from sg100_teleop.run_hand_teleop import (
    DEFAULT_CALIBRATION, ROOT, DirectHandController, build_parser, validate_arguments,
    TerminalCommands, parse_operator_line,
)
from sg100_teleop.tests.test_avp_feature_extractor import build_straight_hand
from sg100_teleop.tests.test_sg100_restricted_avp_backend import FakeDriver
from sg100_teleop.tracking import g7_source, hand_source
from sg100_teleop.tracking.avp_adapter import AVPHandAdapter
from sg100_teleop.tracking.avp_hand_adapter import AVPHandFeatureExtractor
from sg100_teleop.tracking.g7_source import (
    G7HandSource, HhSdkConfig, HhSdkCoil, HhSdkFrame, HhSdkJoint, HhSdkCalibEvent,
    g7_joints_to_hand, load_g7_library,
)
from sg100_teleop.tracking.hand_source import AVPHandSource, HandInputSample, create_hand_retargeter


G7_INDICES = [0, 1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 16, 17, 18, 19, 21, 22, 23, 24]


def positions():
    return build_straight_hand()[G7_INDICES, :3, 3]


def native_frame():
    frame = HhSdkFrame()
    frame.struct_size = ct.sizeof(frame)
    frame.abi_version = 4
    frame.hand = 2
    frame.device_online = 1
    frame.input_seq = 1
    frame.connection_epoch = 1
    frame.decode_ns = frame.solved_ns = (
        time.perf_counter_ns() if sys.platform == "win32" else time.monotonic_ns()
    )
    for joint, xyz in zip(frame.palm_joints, positions()):
        joint.pos_m[:] = xyz
        joint.quat_wxyz[:] = (1, 0, 0, 0)
    return frame


@pytest.mark.parametrize("platform,name", [("win32", "hand_runtime.dll"), ("linux", "libhand_runtime.so")])
def test_sdk_paths(monkeypatch, tmp_path, platform, name):
    monkeypatch.setattr(g7_source, "sys", SimpleNamespace(platform=platform))
    lib = tmp_path / "G7 SDK" / "lib" / name
    lib.parent.mkdir(parents=True)
    lib.touch()
    for path in (lib.parent.parent, lib.parent, lib):
        monkeypatch.setenv("G7_SDK_DIR", str(path))
        assert g7_source._g7_library_path(hand_source.default_g7_sdk_dir()) == lib.resolve()
    with pytest.raises(FileNotFoundError, match="--glove-sdk-dir"):
        load_g7_library(tmp_path / "missing")


def test_windows_com_port_aliases(monkeypatch):
    monkeypatch.setattr(hand_source, "sys", SimpleNamespace(platform="win32"))
    for port in ("com11", r"\\.\COM11", r"\\?\com11"):
        assert hand_source.same_serial_port("COM11", port)
        assert not hand_source.same_serial_port("COM1", port)


def test_installed_g7_runtime():
    sdk = hand_source.default_g7_sdk_dir()
    if not g7_source._g7_library_path(sdk).exists():
        pytest.skip("G7 runtime is not installed")
    # Load and bind the API without creating a handle or opening a serial port.
    source = G7HandSource(sdk, "unused")
    lib = source.load_library()
    assert lib.hh_sdk_abi_version() == 4
    assert source.load_library() is lib


def test_ctypes_layout_matches_vendor_header(tmp_path):
    sdk_dir = g7_source._g7_library_path(hand_source.default_g7_sdk_dir()).parent.parent
    if not (sdk_dir / "include/hand_sdk.h").exists():
        pytest.skip("Vendor header is not installed")
    code = tmp_path / "abi.c"
    code.write_text('''#include <stdio.h>
#include "hand_sdk.h"
int main(void) {
  printf("%zu %zu %zu %zu %zu %zu %zu %zu %zu", sizeof(HhSdkConfig),
    sizeof(HhSdkCoil), sizeof(HhSdkJoint), sizeof(HhSdkFrame),
    offsetof(HhSdkFrame, coils), offsetof(HhSdkFrame, palm_joints),
    offsetof(HhSdkFrame, forearm_joints), sizeof(HhSdkCalibEvent),
    offsetof(HhSdkCalibEvent, detail));
}
''')
    if sys.platform == "win32":
        from sg100_teleop.robot.sg100_sdk_driver import _find_vcvars64
        vcvars = _find_vcvars64()
        if vcvars is None:
            pytest.skip("MSVC x64 compiler is not installed")
        binary = tmp_path / "abi.exe"
        (tmp_path / "compile.bat").write_text(
            '@call "%VCVARS%" >nul || exit /b 1\n'
            'cl /nologo /utf-8 /std:c11 /I"%G7_INCLUDE%" abi.c /Fe:abi.exe\n',
            encoding="ascii",
        )
        subprocess.run(["cmd.exe", "/d", "/c", "compile.bat"], cwd=tmp_path, check=True,
                       env=dict(os.environ, VCVARS=str(vcvars), G7_INCLUDE=str(sdk_dir / "include")))
    else:
        binary = tmp_path / "abi"
        subprocess.run(["gcc", "-I", str(sdk_dir / "include"), str(code), "-o", str(binary)], check=True)
    actual = tuple(map(int, subprocess.check_output([str(binary)], text=True).split()))
    assert actual == (ct.sizeof(HhSdkConfig), ct.sizeof(HhSdkCoil), ct.sizeof(HhSdkJoint),
                      ct.sizeof(HhSdkFrame), HhSdkFrame.coils.offset,
                      HhSdkFrame.palm_joints.offset, HhSdkFrame.forearm_joints.offset,
                      ct.sizeof(HhSdkCalibEvent), HhSdkCalibEvent.detail.offset)


def test_geometry_reuses_features_and_is_invariant_to_g7_axis_rotation():
    hand = g7_joints_to_hand(positions())
    extractor = AVPHandFeatureExtractor()
    expected = extractor.extract(build_straight_hand()).as_dict()
    assert extractor.extract(hand).as_dict() == pytest.approx(expected)
    rotated = positions() @ np.diag([-1.0, -1.0, 1.0]) + [0.1, -0.2, 0.3]
    assert extractor.extract(g7_joints_to_hand(rotated)).as_dict() == pytest.approx(expected, abs=1e-7)
    adapter = AVPHandAdapter(load_calibration(DEFAULT_CALIBRATION))
    retargeter = SG100Retargeter()
    np.testing.assert_allclose(retargeter.retarget(adapter.convert(hand)),
                               retargeter.retarget(adapter.convert(build_straight_hand())))


def source_retargeter(source):
    return create_hand_retargeter(SimpleNamespace(hand_source=source, semantics=DEFAULT_SEMANTICS_PATH))


@pytest.mark.parametrize("abduction", [0.0, 0.25, 0.5, 0.75, 1.0])
def test_g7_uses_hand_mode_targets_and_preserves_thumb_j2_direction(abduction):
    from sg100_teleop.control.grasp_mode import GraspMode, GraspModeController

    state = CanonicalHandState(
        thumb_abduction=abduction, thumb_distal=0.4,
        index_adduction=-0.4, index_flexion=0.5, index_distal=0.3,
        middle_flexion=0.7, middle_distal=0.6,
        little_outward=0.2, little_flexion=0.8, little_distal=0.4,
    )
    avp = source_retargeter("avp")
    g7 = source_retargeter("g7")
    avp_q, g7_q = avp.retarget(state), g7.retarget(state)
    index = g7.joint_order.index("thumb_j2")
    low, high = g7.joint_teleop_range["thumb_j2"]
    assert g7_q[index] == pytest.approx(low + high - avp_q[index])
    assert g7_q[index] == pytest.approx(low + abduction * (high - low))
    expected = GraspModeController(joint_order=avp.joint_order, initial_mode=GraspMode.HAND).apply(
        avp_q, dt_s=1.0,
    )
    expected[index] = g7_q[index]
    np.testing.assert_array_equal(g7_q, expected)
    for joint in ("index_j1", "little_j1"):
        joint_index = g7.joint_order.index(joint)
        assert avp_q[joint_index] != 0.0
        assert g7_q[joint_index] == 0.0
    np.testing.assert_array_equal(avp_q, SG100Retargeter().retarget(state))


@pytest.mark.parametrize("abduction", [0.4, 0.7])
def test_g7_thumb_j2_direction_fix_preserves_partial_and_full_pinch_coordination(abduction):
    state = CanonicalHandState(thumb_opposition=0.9, thumb_abduction=abduction)
    avp, g7 = source_retargeter("avp"), source_retargeter("g7")
    avp_q, avp_stages = avp.retarget_with_stages(state)
    g7_q, g7_stages = g7.retarget_with_stages(state)
    gate = g7.pinch_gate(state.as_dict())
    assert gate == avp.pinch_gate(state.as_dict())
    assert gate > 0
    index = g7.joint_order.index("thumb_j2")
    low, high = g7.joint_teleop_range["thumb_j2"]
    raw_reversed = low + high - avp_stages["raw_retarget_qcmd"][index]
    assert g7_stages["raw_retarget_qcmd"][index] == pytest.approx(raw_reversed)
    assert g7_q[index] == pytest.approx((1 - gate) * raw_reversed + gate * np.deg2rad(-30))
    np.testing.assert_array_equal(np.delete(g7_q, index), np.delete(avp_q, index))
    if gate == 1:
        assert g7_q[index] == pytest.approx(np.deg2rad(-30))
        assert g7.thumb_lock_weight(state.as_dict()) == 0


def test_g7_thumb_debug_preserves_direction_override():
    from sg100_teleop.retargeting.thumb_debug import build_lock_disabled_retargeter
    g7 = source_retargeter("g7")
    debug = build_lock_disabled_retargeter(
        DEFAULT_SEMANTICS_PATH, reverse_base_joints=g7.reverse_base_joints,
        input_source="g7",
    )
    assert debug.reverse_base_joints == frozenset(("thumb_j2",))
    assert debug.fixed_joint_targets == g7.fixed_joint_targets
    state = CanonicalHandState(thumb_abduction=0.2, thumb_opposition=0.8,
                               index_flexion=0.9, middle_flexion=0.9, little_flexion=0.9)
    index = g7.joint_order.index("thumb_j2")
    assert debug.retarget(state)[index] == g7.retarget(state)[index]


def test_direction_override_rejects_unknown_joint_names():
    with pytest.raises(ValueError, match="Unknown joints"):
        SG100Retargeter(reverse_base_joints=("not_a_joint",))


@pytest.mark.parametrize("points", [np.zeros((20, 3)), np.zeros((21, 3)), np.full((21, 3), np.nan)])
def test_bad_g7_geometry_is_rejected(points):
    with pytest.raises(ValueError):
        g7_joints_to_hand(points)


@pytest.mark.parametrize("field,value,reason", [
    ("device_online", 0, "G7_OFFLINE"), ("status", 2, "G7_STATUS_2"),
    ("status", 3, "G7_STATUS_3"), ("stale", 1, "G7_STALE"),
    ("input_discontinuous", 1, "G7_DISCONTINUITY"),
    ("mag_guard_reset", 1, "G7_DISCONTINUITY"), ("solved_ns", 1, "G7_STALE"),
    ("decode_ns", 1, "G7_STALE"), ("input_seq", 0, "G7_MISSING_SEQUENCE"),
])
def test_native_status_invalidates_sample(field, value, reason):
    source = G7HandSource("unused", "unused")
    frame = native_frame()
    setattr(frame, field, value)
    sample = source._convert_frame(frame)
    assert not sample.valid and sample.reason == reason and sample.hand is None


def test_windows_qpc_preserves_age_in_monotonic_time(monkeypatch):
    source = G7HandSource("unused", "unused", max_frame_age_s=0.1)
    frame = native_frame()
    monkeypatch.setattr(g7_source, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(g7_source, "time", SimpleNamespace(
        perf_counter_ns=lambda: 5_000_000_000, monotonic_ns=lambda: 2_000_000_000,
    ))
    frame.decode_ns, frame.solved_ns = 4_980_000_000, 4_995_000_000
    sample = source._convert_frame(frame)
    assert sample.valid and sample.received_monotonic_ns == 1_980_000_000
    frame.decode_ns = 4_899_999_999
    assert source._convert_frame(frame).reason == "G7_STALE"
    frame.decode_ns, frame.solved_ns = 4_980_000_000, 5_000_000_001
    assert source._convert_frame(frame).reason == "G7_STALE"


def test_wrong_hand_and_connection_epoch():
    source = G7HandSource("unused", "unused")
    frame = native_frame()
    first = source._convert_frame(frame)
    assert first.valid
    frame.connection_epoch += 1
    assert source._convert_frame(frame).reason == "G7_CONNECTION_CHANGED"
    frame.hand = 1
    with pytest.raises(ValueError, match="right G7"):
        source._convert_frame(frame)


def test_sdk_lifecycle_uses_one_thread_and_deduplicates(monkeypatch):
    calls = []
    frame = native_frame()

    class FakeSDK:
        def hh_sdk_create(self, cfg):
            calls.append(("create", threading.get_ident()))
            assert cfg._obj.hand == 0
            return 1

        def hh_sdk_set_pinch_enabled(self, handle, enabled):
            calls.append(("set_pinch", threading.get_ident()))
            assert enabled == 0
            return 0

        def hh_sdk_get_pinch_enabled(self, handle, out):
            calls.append(("get_pinch", threading.get_ident()))
            out._obj.value = 0
            return 0

        def hh_sdk_update(self, handle):
            calls.append(("update", threading.get_ident()))
            time.sleep(0.001)
            return 0

        def hh_sdk_get_latest_frame(self, handle, out):
            ct.memmove(out, ct.byref(frame), ct.sizeof(frame))
            return 0

        def hh_sdk_destroy(self, handle):
            calls.append(("destroy", threading.get_ident()))

    monkeypatch.setattr("sg100_teleop.tracking.g7_source.load_g7_library", lambda _: FakeSDK())
    source = G7HandSource("unused", "unused", max_frame_age_s=1)
    try:
        source.start()
        deadline = time.monotonic() + 1
        sample = None
        while sample is None and time.monotonic() < deadline:
            sample = source.poll()
            time.sleep(0.001)
        assert sample is not None and sample.valid
        assert source.poll() is None
    finally:
        source.close()
    assert [name for name, _ in calls[:4]] == ["create", "set_pinch", "get_pinch", "update"]
    assert sum(name == "set_pinch" for name, _ in calls) == 1
    assert sum(name == "get_pinch" for name, _ in calls) == 1
    assert calls[0][0] == "create" and calls[-1][0] == "destroy"
    assert len({tid for _, tid in calls}) == 1
    assert calls[0][1] != threading.get_ident()


@pytest.mark.parametrize("set_result,get_result,enabled,error,expected_calls", [
    (1, 0, 0, r"set_pinch_enabled\(0\) failed: code=1", ["create", "set_pinch", "destroy"]),
    (0, 1, 0, "get_pinch_enabled failed: code=1", ["create", "set_pinch", "get_pinch", "destroy"]),
    (0, 0, 1, "pinch optimization is still enabled", ["create", "set_pinch", "get_pinch", "destroy"]),
])
def test_sdk_pinch_disable_failure_aborts_before_update(
    monkeypatch, set_result, get_result, enabled, error, expected_calls,
):
    calls = []

    class FakeSDK:
        def hh_sdk_create(self, cfg):
            calls.append("create")
            return 1

        def hh_sdk_set_pinch_enabled(self, handle, value):
            calls.append("set_pinch")
            assert value == 0
            return set_result

        def hh_sdk_get_pinch_enabled(self, handle, out):
            calls.append("get_pinch")
            out._obj.value = enabled
            return get_result

        def hh_sdk_update(self, handle):
            calls.append("update")
            raise AssertionError("Cannot update before SDK pinch is disabled")

        def hh_sdk_destroy(self, handle):
            calls.append("destroy")

    monkeypatch.setattr("sg100_teleop.tracking.g7_source.load_g7_library", lambda _: FakeSDK())
    source = G7HandSource("unused", "unused")
    try:
        with pytest.raises(RuntimeError, match=error):
            source.start()
    finally:
        source.close()
    assert calls == expected_calls
    assert source._sample is None


def test_invalid_frame_is_not_hidden_by_a_newer_valid_frame():
    source = G7HandSource("unused", "unused")
    valid = source._convert_frame(native_frame())
    source._pending_invalid = replace(valid, valid=False, hand=None, reason="G7_DISCONTINUITY")
    source._sample = replace(valid, sequence=(1, 2))
    assert not source.poll().valid
    assert source.poll().valid
    assert source.poll() is None


def controller_with_backend():
    driver = FakeDriver()
    backend = SG100RestrictedAVPBackend(driver, joint_allowlist=("index_j3",))
    controller = DirectHandController(
        AVPHandAdapter(load_calibration(DEFAULT_CALIBRATION)), SG100Retargeter(),
        JointCommandFilter(11), backend=backend,
    )
    sample = HandInputSample(g7_joints_to_hand(positions()), 1, 1_000_000_000)
    controller.ingest(sample, 1_000_000_000)
    return controller, driver, sample


def test_c_then_a_is_required_and_sends_only_allowlisted_joints():
    controller, driver, _ = controller_with_backend()
    now = 1_000_000_000
    assert controller.tick(now, 0.01) is None
    assert "rejected" in controller.command("A", now)
    assert not driver.active_calls
    assert controller.command("C", now) == "ANCHORED_ZERO_OUTPUT"
    assert driver.zero_calls and not driver.active_calls
    assert controller.command("A", now) == "ENABLED"
    controller.tick(now, 0.01)
    assert len(driver.active_calls) == 1
    assert driver.active_calls[0][0] == (5,)


@pytest.mark.parametrize("fault", ["stale", "invalid", "geometry", "feedback", "loop_stall"])
def test_bad_input_or_transport_passively_stops_and_requires_reanchor(fault):
    controller, driver, sample = controller_with_backend()
    now = 1_000_000_000
    controller.command("C", now)
    controller.command("A", now)
    if fault == "invalid":
        controller.ingest(replace(sample, valid=False, reason="G7_STATUS_2"), now)
    elif fault == "geometry":
        bad_hand = sample.hand.copy()
        bad_hand[1, 0, 3] = np.nan
        controller.ingest(replace(sample, hand=bad_hand), now)
    elif fault == "feedback":
        driver.feedback = None
    if fault == "stale":
        now += 100_000_001
    controller.tick(now, 0.2 if fault == "loop_stall" else 0.01)
    assert not controller.enabled and not controller.anchored
    assert driver.hold_calls > 0 and not driver.active_calls
    controller.ingest(replace(sample, received_monotonic_ns=now), now)
    assert "rejected" in controller.command("A", now)


def test_estop_stays_latched_after_tracking_recovery():
    controller, driver, sample = controller_with_backend()
    controller.command("C", sample.received_monotonic_ns)
    controller.command("A", sample.received_monotonic_ns)
    controller.command("E", sample.received_monotonic_ns)
    controller.ingest(sample, sample.received_monotonic_ns)
    assert "rejected" in controller.command("C", sample.received_monotonic_ns)
    assert controller.backend.estopped and not driver.active_calls


def test_tracking_recovery_updates_state_but_does_not_enable_output():
    controller, driver, sample = controller_with_backend()
    controller.ingest(replace(sample, hand=None, valid=False, reason="G7_STATUS_2"), sample.received_monotonic_ns)
    assert controller.reason == "G7_STATUS_2"
    controller.ingest(sample, sample.received_monotonic_ns)
    assert controller.reason == "TRACKING_READY_PRESS_C"
    assert not controller.enabled and not controller.anchored and not driver.active_calls


@pytest.mark.parametrize("line,expected", [
    ("C", ["C"]), ("a", ["A"]), ("Ｃ", ["C"]),
    ("C A", ["C", "A"]), ("c、a", ["C", "A"]),
    ("Ｃ，Ａ", ["C", "A"]), ("CA", ["C", "A"]),
    ("", []), ("enable", ["ENABLE"]),
    ("C anchor", ["C ANCHOR"]),
])
def test_operator_input_normalization(line, expected):
    assert parse_operator_line(line) == expected


def test_pasted_commands_are_drained_without_more_input():
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd) as stream:
        try:
            commands = TerminalCommands(stream)
            os.write(write_fd, b"C\nA\nD\n")
            assert commands.poll() == "C"
            # The writer remains open and has no new bytes. Both commands
            # must still be delivered from our buffer on later cycles.
            assert commands.poll() == "A"
            assert commands.poll() == "D"
            assert commands.poll() is None
        finally:
            os.close(write_fd)
        assert commands.poll() == ""


def test_windows_console_waits_for_enter_and_handles_eof(monkeypatch):
    keys = iter("X\bCA\r\x1a")
    console = SimpleNamespace(kbhit=lambda: True, getwch=lambda: next(keys))
    monkeypatch.setitem(sys.modules, "msvcrt", console)
    with open(os.devnull) as stream:
        commands = TerminalCommands(stream)
        commands._console = True
        assert commands.poll() == "C"
        assert commands.poll() == "A"
        assert commands.poll() == ""


def test_avp_duplicate_frames_do_not_refresh_freshness():
    tracking = SimpleNamespace(frame_sequence=1, received_monotonic_ns=123,
                               right_hand_valid=True, right=build_straight_hand())
    source = AVPHandSource("unused")
    source.streamer = SimpleNamespace(get_latest=lambda: tracking)
    assert source.poll().received_monotonic_ns == 123
    assert source.poll() is None
    tracking.right_hand_valid = False
    assert not source.poll().valid


@pytest.mark.parametrize("argv", [
    [], ["--no-mujoco"], ["--no-mujoco", "--hand-source", "g7"],
    ["--no-mujoco", "--ip", "example", "--control-hz", "nan"],
    ["--no-mujoco", "--hand-source", "g7", "--glove-port", "/dev/fake",
     "--hand-backend", "real", "--hand-port", "/dev/fake"],
])
def test_cli_rejects_invalid_configuration_before_opening_devices(argv):
    parser = build_parser()
    with pytest.raises(SystemExit):
        validate_arguments(parser, parser.parse_args(argv))


def test_direct_route_has_no_mujoco_avp_or_arm_dependency():
    code = '''import sys
sys.modules["mujoco"] = None
sys.modules["avp_stream"] = None
sys.modules["sg100_teleop.kinematics.rm65_ik"] = None
from sg100_teleop.sim.run_avp_sg100_sim import main
try:
    main(["--no-mujoco", "--hand-source", "g7"])
except SystemExit as exc:
    assert exc.code == 2
else:
    raise AssertionError("missing glove port must be rejected")
'''
    result = subprocess.run([sys.executable, "-c", code], cwd=ROOT, text=True, capture_output=True)
    assert result.returncode == 0, result.stderr
    assert "requires --glove-port" in result.stderr


@pytest.mark.parametrize("failure", [None, "source", "connect", "realtime", "poll", "stop", "fault"])
def test_complete_direct_runtime_and_cleanup_without_devices(monkeypatch, tmp_path, failure):
    from sg100_teleop import run_hand_teleop as runner

    calls = []

    class Driver(FakeDriver):
        @property
        def latest_feedback(self):
            return self.feedback

        @property
        def diagnostics(self):
            diagnostics = super().diagnostics
            if self.fault_active:
                diagnostics.update({
                    "error_frames": 1,
                    "last_sdk_error": {
                        "source_address": 0xFD, "source_address_hex": "0xFD",
                        "result": 6, "result_name": "CMD_TIMEOUT",
                    },
                })
            return diagnostics

        def connect(self):
            calls.append("connect")
            if failure == "connect":
                raise RuntimeError("connect failed")

        def start(self):
            calls.append("start")

        def enter_realtime(self):
            calls.append("realtime")
            if failure == "realtime":
                raise RuntimeError("realtime failed")

        def stop(self):
            calls.append("passive")
            if failure == "stop":
                raise RuntimeError("stop failed")

        def disconnect(self):
            calls.append("disconnect")

    driver = Driver()

    class Source:
        polls = 0

        def start(self):
            calls.append("source_start")
            if failure == "source":
                raise RuntimeError("source failed")

        def poll(self):
            self.polls += 1
            if failure == "poll":
                raise RuntimeError("poll failed")
            if failure == "fault" and self.polls >= 2:
                driver.fault_active = True
            now = time.monotonic_ns()
            driver.feedback.received_monotonic_ns = now
            return HandInputSample(g7_joints_to_hand(positions()), now, now)

        def close(self):
            calls.append("source_close")

    monkeypatch.setitem(sys.modules, "mujoco", None)
    monkeypatch.setitem(sys.modules, "avp_stream", None)
    monkeypatch.setattr(runner, "create_hand_source", lambda _: Source())
    monkeypatch.setattr("sg100_teleop.robot.sg100_sdk_driver.SG100SDKDriver", lambda *a, **kw: driver)
    log_dir = tmp_path / "session"
    argv = ["--no-mujoco", "--hand-source", "g7", "--glove-port", "/dev/fake-glove",
            "--hand-backend", "real", "--hand-port", "/dev/fake-hand",
            "--sg100-real-joints", "index_j3", "--log-dir", str(log_dir), "--duration", "0.5"]
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd) as stdin:
        try:
            os.write(write_fd, b"C\nA\nD\nQ\n")
            monkeypatch.setattr(sys, "stdin", stdin)
            if failure is None:
                from sg100_teleop.sim.run_avp_sg100_sim import main as sim_main
                # Bypass model loading and all MuJoCo/AVP imports.
                assert sim_main(argv + ["--model", "/nonexistent/model.xml"]) == 0
            elif failure == "stop":
                assert runner.main(argv) == 1
            elif failure == "fault":
                assert runner.main(argv) == 0
            else:
                with pytest.raises(RuntimeError, match="failed"):
                    runner.main(argv)
        finally:
            os.close(write_fd)
    assert calls[-3:] == ["passive", "disconnect", "source_close"]
    if failure in (None, "stop"):
        assert calls[:4] == ["source_start", "connect", "start", "realtime"]
        assert len(driver.zero_calls) == 1 and len(driver.active_calls) == 1
    else:
        assert not driver.active_calls
    records = [json.loads(line) for line in (log_dir / "real_hardware_errors.jsonl").read_text().splitlines()]
    assert records[0]["details"]["context"]["retarget_reverse_base_joints"] == ["thumb_j2"]
    assert records[-1]["details"]["outcome"] == ("stopped" if failure in (None, "fault") else "error")
    if failure in (None, "stop"):
        operator = [row for row in records if row["event"] == "OPERATOR_COMMAND"]
        assert [row["details"]["command"] for row in operator] == ["C", "A", "D"]
        assert operator[1]["details"]["enabled"] is True
    if failure == "fault":
        fault = next(row for row in records if row["event"] == "SG100_FAULT")
        diagnostics = fault["details"]["driver_diagnostics"]
        assert diagnostics["last_sdk_error"]["result_name"] == "CMD_TIMEOUT"
        assert diagnostics["last_sdk_error"]["source_address"] == 0xFD
        assert fault["details"]["feedback_age_ms"] >= 0
        assert len(fault["details"]["q_filtered_canonical_rad"]) == 11
        assert len(fault["details"]["last_sent_sdk_target_deg"]) == 11
