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
from sg100_teleop.retargeting.sg100_retargeter import SG100Retargeter
from sg100_teleop.robot.sg100_restricted_avp_backend import SG100RestrictedAVPBackend
from sg100_teleop.run_hand_teleop import (
    DEFAULT_CALIBRATION, ROOT, DirectHandController, build_parser, validate_arguments,
)
from sg100_teleop.tests.test_avp_feature_extractor import build_straight_hand
from sg100_teleop.tests.test_sg100_restricted_avp_backend import FakeDriver
from sg100_teleop.tracking.avp_adapter import AVPHandAdapter
from sg100_teleop.tracking.avp_hand_adapter import AVPHandFeatureExtractor
from sg100_teleop.tracking.g7_source import (
    G7HandSource, HhSdkConfig, HhSdkCoil, HhSdkFrame, HhSdkJoint,
    g7_joints_to_hand, load_g7_library,
)
from sg100_teleop.tracking.hand_source import AVPHandSource, HandInputSample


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
    frame.decode_ns = frame.solved_ns = time.monotonic_ns()
    for joint, xyz in zip(frame.palm_joints, positions()):
        joint.pos_m[:] = xyz
        joint.quat_wxyz[:] = (1, 0, 0, 0)
    return frame


def test_ctypes_layout_matches_vendor_header(tmp_path):
    sdk_dir = Path(os.environ.get("G7_SDK_DIR", Path.home() / "G7_sdk_1.2.8.7_linux_x86_64"))
    if not (sdk_dir / "include/hand_sdk.h").exists():
        pytest.skip("Vendor header is not installed")
    code = tmp_path / "abi.c"
    code.write_text('''#include <stdio.h>
#include "hand_sdk.h"
int main(void) {
  printf("%zu %zu %zu %zu %zu %zu %zu", sizeof(HhSdkConfig),
    sizeof(HhSdkCoil), sizeof(HhSdkJoint), sizeof(HhSdkFrame),
    offsetof(HhSdkFrame, coils), offsetof(HhSdkFrame, palm_joints),
    offsetof(HhSdkFrame, forearm_joints));
}
''')
    binary = tmp_path / "abi"
    subprocess.run(["gcc", "-I", str(sdk_dir / "include"), str(code), "-o", str(binary)], check=True)
    actual = tuple(map(int, subprocess.check_output([str(binary)], text=True).split()))
    assert actual == (ct.sizeof(HhSdkConfig), ct.sizeof(HhSdkCoil), ct.sizeof(HhSdkJoint),
                      ct.sizeof(HhSdkFrame), HhSdkFrame.coils.offset,
                      HhSdkFrame.palm_joints.offset, HhSdkFrame.forearm_joints.offset)
    # Loads the supplied native binary and queries the ABI; opens no device.
    assert load_g7_library(sdk_dir).hh_sdk_abi_version() == 4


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
    frame.solved_ns = time.monotonic_ns()

    class FakeSDK:
        def hh_sdk_create(self, cfg):
            calls.append(("create", threading.get_ident()))
            assert cfg._obj.hand == 0
            return 1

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
    assert calls[0][0] == "create" and calls[-1][0] == "destroy"
    assert len({tid for _, tid in calls}) == 1
    assert calls[0][1] != threading.get_ident()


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


@pytest.mark.parametrize("failure", [None, "source", "connect", "realtime", "poll", "stop"])
def test_complete_direct_runtime_and_cleanup_without_devices(monkeypatch, tmp_path, failure):
    from sg100_teleop import run_hand_teleop as runner

    calls = []

    class Driver(FakeDriver):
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
        def start(self):
            calls.append("source_start")
            if failure == "source":
                raise RuntimeError("source failed")

        def poll(self):
            if failure == "poll":
                raise RuntimeError("poll failed")
            now = time.monotonic_ns()
            driver.feedback.received_monotonic_ns = now
            return HandInputSample(g7_joints_to_hand(positions()), now, now)

        def close(self):
            calls.append("source_close")

    monkeypatch.setitem(sys.modules, "mujoco", None)
    monkeypatch.setitem(sys.modules, "avp_stream", None)
    monkeypatch.setattr(runner, "create_hand_source", lambda _: Source())
    monkeypatch.setattr("sg100_teleop.robot.sg100_sdk_driver.SG100SDKDriver", lambda *a, **kw: driver)
    operator_input = tmp_path / "commands.txt"
    operator_input.write_text("C\nA\nD\nQ\n")
    log_dir = tmp_path / "session"
    argv = ["--no-mujoco", "--hand-source", "g7", "--glove-port", "/dev/fake-glove",
            "--hand-backend", "real", "--hand-port", "/dev/fake-hand",
            "--sg100-real-joints", "index_j3", "--log-dir", str(log_dir)]
    with operator_input.open() as stdin:
        monkeypatch.setattr(sys, "stdin", stdin)
        if failure is None:
            from sg100_teleop.sim.run_avp_sg100_sim import main as sim_main
            # The existing entry point must bypass model loading and all
            # MuJoCo/AVP imports when routed to direct G7 control.
            assert sim_main(argv + ["--model", "/nonexistent/model.xml"]) == 0
        elif failure == "stop":
            assert runner.main(argv) == 1
        else:
            with pytest.raises(RuntimeError, match="failed"):
                runner.main(argv)
    assert calls[-3:] == ["passive", "disconnect", "source_close"]
    if failure in (None, "stop"):
        assert calls[:4] == ["source_start", "connect", "start", "realtime"]
        assert len(driver.zero_calls) == 1 and len(driver.active_calls) == 1
    else:
        assert not driver.active_calls
    records = [json.loads(line) for line in (log_dir / "real_hardware_errors.jsonl").read_text().splitlines()]
    assert records[-1]["details"]["outcome"] == ("error" if failure else "stopped")
