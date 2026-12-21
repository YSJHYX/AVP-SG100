"""Quest TCP, held targets, and G7 freshness without opening any hardware."""

from pathlib import Path
import socket
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sg100_teleop.sim.run_avp_arm_hand_sim import build_arg_parser, main
from sg100_teleop.tests.test_avp_feature_extractor import build_straight_hand
from sg100_teleop.tracking.arm_hand_sources import ArmHandSources, describe_inputs
from sg100_teleop.tracking.frame_gate import TrackingFrameGate, TrackingFrameStatus
from sg100_teleop.tracking.hand_source import HandInputSample
from sg100_teleop.tracking.meta_source import MetaPoseClutch, MetaWristSource, parse_controller_line
from sg100_teleop.web_ui.runtime import StationConfig


def pose_line(x, enabled, n):
    return f"{x},0.2,0.3,0,0,0,1,{int(enabled)},0,{n},{n / 120:.6f}\n".encode()


def read_frame(source, after=0):
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        result = source.get_latest()
        if result is not None and result.sequence > after:
            return result
        time.sleep(.001)
    pytest.fail("No complete Quest controller record arrived")


def test_tcp_frames_pause_resume_and_keep_real_heartbeat():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        source = MetaWristSource(*listener.getsockname(), connection_timeout=1)
        source.start()
        connection, _ = listener.accept()
        try:
            with connection:
                record = pose_line(0.10, True, 1)
                connection.sendall(record[:12])
                assert source.get_latest() is None
                connection.sendall(record[12:] + b'#VR_DIAG {"schema":1}\n')
                first = read_frame(source)
                np.testing.assert_allclose(first.wrist[:3, 3], [0.10, 0.2, 0.3])
                assert not first.paused

                # GetTickCount64 can report the same time for two local TCP
                # sends on Windows. Measure a heartbeat across one clock tick.
                time.sleep(time.get_clock_info("monotonic").resolution)
                connection.sendall(pose_line(0.30, False, 2))
                held = read_frame(source, first.sequence)
                assert held.paused and held.received_monotonic_ns > first.received_monotonic_ns
                np.testing.assert_array_equal(held.wrist, first.wrist)
                # A repeated wire record cannot extend the watchdog deadline.
                connection.sendall(pose_line(0.90, True, 2))
                assert source.get_latest() is held

                connection.sendall(pose_line(0.90, True, 3))
                resumed = read_frame(source, held.sequence)
                assert not resumed.paused
                np.testing.assert_allclose(resumed.wrist, held.wrist)
                connection.sendall(pose_line(0.95, True, 4))
                moved = read_frame(source, resumed.sequence)
                np.testing.assert_allclose(moved.wrist[:3, 3], [0.15, 0.2, 0.3])

                connection.sendall(b"#VR_INPUT_INVALID position_tracking_lost\n")
                invalid = read_frame(source, moved.sequence)
                assert invalid.wrist is None and invalid.reason == "position_tracking_lost"
                connection.sendall(b'#VR_DIAG {"schema":1}\n' + pose_line(0.95, True, 4))
                assert source.get_latest() is invalid
                connection.sendall(pose_line(0.95, False, 5))
                recovered = read_frame(source, invalid.sequence)
                assert recovered.wrist is not None and recovered.paused and not recovered.reason
        finally:
            source.close()


def test_untrusted_meta_diagnostic_cannot_print_control_characters():
    source = MetaWristSource("unused", 1, connection_timeout=1)
    for payload in (b"x" * 1024, b"evil\x1b[2J", b"invalid\xff"):
        source._receive_line(b"#VR_INPUT_INVALID " + payload)
        assert source._latest.reason == "VR_INPUT_INVALID"
        assert source._latest.wrist is None
    source._receive_line(b"not a pose")
    assert source._latest.reason == "INVALID_RECORD"


def test_joint_input_failure_then_paused_recovery_and_disconnect():
    meta = MetaWristSource("unused", 1, connection_timeout=1)
    meta.get_latest = lambda: meta._latest
    meta._receive_line(b"#VR_INPUT_INVALID position_source_is_not_right_touch")
    stamp = meta._latest.received_monotonic_ns
    glove = iter((HandInputSample(None, 1, stamp, False, "G7_STATUS_2"),
                  HandInputSample(build_straight_hand(), 2, stamp)))
    sources = ArmHandSources(meta=meta, glove=SimpleNamespace(poll=lambda: next(glove, None)), timeout_s=1)
    invalid = sources.get_latest(None, now_ns=stamp)
    assert not invalid.right_hand_valid
    status = sources.input_status()
    assert status == {"Meta": "position_source_is_not_right_touch", "G7": "G7_STATUS_2"}
    assert "Touch" in describe_inputs(status) and "手套在线" in describe_inputs(status)
    meta._receive_line(pose_line(.1, False, 1))
    recovered = sources.get_latest(None)
    assert recovered.right_hand_valid and recovered.arm_paused
    assert sources.input_status() == {"Meta": "PAUSED", "G7": "OK"}
    assert sources.get_latest(None) is recovered
    meta.close()
    assert not sources.get_latest(None).right_hand_valid
    assert sources.input_status() == {"Meta": "TCP_DISCONNECTED", "G7": "OK"}
    assert not sources.get_latest(None, now_ns=stamp + 1_000_000_001).right_hand_valid
    assert sources.input_status()["G7"] == "STALE"


def test_invalid_input_blocks_confirmation_before_watchdog_disarms():
    gate = TrackingFrameGate(.1, .1, started_monotonic_ns=0)
    assert not gate.ready_for_confirmation(0)
    frame = SimpleNamespace(frame_sequence=1, received_monotonic_ns=1, right_hand_valid=True)
    assert gate.inspect(frame, 1) == TrackingFrameStatus.CANDIDATE
    gate.accept(1)
    assert gate.inspect(frame, 2) == TrackingFrameStatus.DUPLICATE
    assert gate.ready_for_confirmation(2)
    frame.frame_sequence = 2
    frame.right_hand_valid = False
    assert gate.inspect(frame, 3) == TrackingFrameStatus.INVALID
    assert not gate.ready_for_confirmation(3) and not gate.tracking_timed_out(3)
    gate.accept(4)
    gate.reject_malformed()
    assert not gate.ready_for_confirmation(4)
    gate.accept(5)
    assert not gate.ready_for_confirmation(100_000_006)


def test_clutch_resume_preserves_rotation_and_follows_next_delta():
    clutch = MetaPoseClutch()
    first = np.eye(4)
    first[:3, :3] = Rotation.from_euler("x", 15, degrees=True).as_matrix()
    moved = np.eye(4)
    moved[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    np.testing.assert_allclose(clutch.update(first, paused=False), first)
    np.testing.assert_allclose(clutch.update(moved, paused=True), first)
    np.testing.assert_allclose(clutch.update(moved, paused=False), first, atol=1e-12)
    next_pose = moved.copy()
    delta = Rotation.from_euler("y", 10, degrees=True).as_matrix()
    next_pose[:3, :3] = delta @ moved[:3, :3]
    actual = clutch.update(next_pose, paused=False)
    np.testing.assert_allclose(actual[:3, :3], delta @ first[:3, :3], atol=1e-12)


def test_invalid_legacy_quest_packet_cannot_supply_a_pose():
    sample = parse_controller_line(b"0,0,0,0,0,0,1,1,0")
    assert sample.sequence is None and sample.tracking_enabled
    with pytest.raises(ValueError):
        parse_controller_line(b"0,0,0,0,0,0,0,1,0")


def test_missing_glove_runtime_stops_before_robot_connection(tmp_path, monkeypatch):
    def unexpected_connection(*args, **kwargs):
        pytest.fail("Robot connection attempted before checking the G7 runtime")

    monkeypatch.setattr("sg100_teleop.robot.rm65_real.RM65RealBackend.connect", unexpected_connection)
    monkeypatch.setattr("sg100_teleop.robot.sg100_sdk_driver.SG100SDKDriver.connect", unexpected_connection)
    with pytest.raises(FileNotFoundError, match="G7 runtime"):
        main([
            "--arm-source", "meta", "--hand-source", "g7", "--glove-port", "COM9",
            "--glove-sdk-dir", str(tmp_path), "--arm-backend", "real",
            "--arm-ip", "127.0.0.1", "--hand-backend", "real", "--hand-port", "COM11",
            "--origin-position", "false", "--wrist-roll-ik",
        ])


def test_quest_pause_pairs_current_glove_and_never_hides_glove_timeout():
    hand = build_straight_hand()
    meta = SimpleNamespace(latest=SimpleNamespace(sequence=1, received_monotonic_ns=1_000_000_000,
                                                 wrist=np.eye(4), paused=True))
    meta.get_latest = lambda: meta.latest
    glove = iter((HandInputSample(hand, 1, 980_000_000), HandInputSample(hand.copy(), 2, 1_010_000_000)))
    inputs = ArmHandSources(meta=meta, glove=SimpleNamespace(poll=lambda: next(glove, None)), timeout_s=.1)
    first = inputs.get_latest(None, now_ns=1_000_000_000)
    meta.latest.sequence = 2
    meta.latest.received_monotonic_ns = 1_020_000_000
    second = inputs.get_latest(None, now_ns=1_020_000_000)
    assert first.right_hand_valid and second.right_hand_valid and second.arm_paused
    assert second.hand is not first.hand and second.received_monotonic_ns == 1_010_000_000
    meta.latest.received_monotonic_ns = 1_200_000_000
    assert not inputs.get_latest(None, now_ns=1_200_000_000).right_hand_valid


def test_workbench_launches_quest_and_glove_without_avp():
    config = StationConfig.parse({"arm_source": "meta", "hand_source": "g7", "avp_ip": "",
                                  "meta_ip": "192.168.1.20", "meta_port": "5555",
                                  "glove_profile": "recording/g7_right_profile.bin"})
    parser = build_arg_parser()
    args = parser.parse_args(config.tracking_arguments())
    assert args.ip is None and args.arm_source == "meta" and args.hand_source == "g7"
    assert args.meta_ip == "192.168.1.20" and args.meta_port == 5555
    assert args.glove_profile == Path("recording/g7_right_profile.bin")
    with pytest.raises(ValueError, match="不同的串口"):
        StationConfig.parse({"hand_source": "g7", "glove_port": "/dev/ttyUSB0"})
