"""Offline coverage of JSON pose upload, motion gates and episode annotations."""
from __future__ import annotations

from io import BytesIO
import json
from pathlib import Path
import re
import time

import numpy as np
import pytest

from sg100_teleop.control.dagger_pose import ARM_JOINT_NAMES, DaggerPose, MAX_POSE_BYTES
from sg100_teleop.control.return_home import ReturnHomeCycle
from sg100_teleop.robot.rm65_real import RM65RealBackend
from sg100_teleop.robot.sg100_driver import SG100CommandLimitContract, SG100HardwareMap
from sg100_teleop.sim.combined_robot_layout import SG100_JOINT_ORDER
from sg100_teleop.tests.test_collection_workbench import browser, station
from sg100_teleop.tests.test_connected_return_home import Hand
from sg100_teleop.tests.test_robot_backend_units import FakeSdkArm
from sg100_teleop.web_ui.channel import OperatorBridge


@pytest.fixture
def pose():
    return {"schema_version": 1, "event": "emergency_stop", "unit": "rad",
            "angle_type": "absolute_joint_position", "snapshot_complete": True,
            "arm_joint_names": list(ARM_JOINT_NAMES), "hand_joint_names": list(SG100_JOINT_ORDER),
            "arm_joint_angles_rad": [.05, -1.83, 2.15, -.19, -1.66, -1.28],
            "hand_joint_angles_rad": [.02, -.541052, .08, .12, .28, .22, -.15, .32, -.06, .24, .18],
            # These are deliberately different and must never become targets.
            "hand_last_command_rad": [1.] * 11, "state17_rad": [1.] * 17}


def upload(client, value, filename="initial.json", *, raw=None):
    token = re.search(rb'name="workbench-token" content="([^"]+)"', client.get("/").data).group(1).decode()
    content = json.dumps(value).encode() if raw is None else raw
    return client.post("/api/dagger-pose", data={"pose": (BytesIO(content), filename)},
                       headers={"X-Workbench-Token": token})


def test_pose_orders_both_vectors_by_name_and_uses_only_measured_fields(pose):
    expected = DaggerPose.parse(pose)
    for prefix in ("arm", "hand"):
        pose[f"{prefix}_joint_names"].reverse()
        pose[f"{prefix}_joint_angles_rad"].reverse()
    assert DaggerPose.read(b"\xef\xbb\xbf" + json.dumps(pose).encode()) == expected
    assert DaggerPose.parse(expected.payload()) == expected
    assert expected.hand != tuple(pose["hand_last_command_rad"])


@pytest.mark.parametrize("field,value", [
    ("unit", "deg"), ("angle_type", "relative"), ("schema_version", True),
    ("snapshot_complete", False), ("arm_joint_angles_rad", [0.] * 5),
    ("snapshot_complete", "false"),
    ("hand_joint_angles_rad", [0.] * 10 + [None]),
    ("hand_joint_angles_rad", [0.] * 10 + [True]),
    ("hand_joint_angles_rad", [0.] * 10 + ["0"]),
    ("hand_joint_angles_rad", [0.] * 10 + [float("nan")]),
    ("arm_joint_angles_rad", [0.] * 5 + [float("inf")]),
    ("arm_joint_angles_rad", [0.] * 5 + [10 ** 400]),
    ("hand_joint_names", ["thumb_j1"] * 11),
])
def test_invalid_pose_never_reaches_devices(browser, station, pose, field, value):
    client, action = browser
    action("start")
    before = station.client.snapshot()
    pose[field] = value
    response = upload(client, pose)
    assert response.status_code == 400
    assert station.client.snapshot()["return_home"] == before["return_home"]
    assert not station.snapshot()["dagger"]


@pytest.mark.parametrize("filename,content", [("pose.txt", b"{}"), ("pose.json", b"{oops"),
                                               ("pose.json", b"\xff"), ("pose.json", b" " * (MAX_POSE_BYTES + 1))])
def test_upload_requires_json_file_with_valid_bounded_contents(browser, filename, content):
    client, _ = browser
    assert upload(client, None, filename, raw=content).status_code == 400


def test_upload_requires_local_token_and_single_file(browser, pose):
    client, _ = browser
    assert client.post("/api/dagger-pose", data={"pose": (BytesIO(b"{}"), "p.json")}).status_code == 403
    token = re.search(rb'name="workbench-token" content="([^"]+)"', client.get("/").data).group(1).decode()
    assert client.post("/api/dagger-pose", headers={"X-Workbench-Token": token}).status_code == 400
    assert client.post("/api/dagger-pose", data={"pose": [(BytesIO(b"{}"), "a.json"), (BytesIO(b"{}"), "b.json")]},
                       headers={"X-Workbench-Token": token}).status_code == 400
    assert upload(client, pose).status_code == 400  # devices are not prepared


def test_upload_to_save_auto_dagger_is_one_episode_and_survives_refresh(browser, station, pose):
    client, action = browser
    action("start")
    assert upload(client, pose).status_code == 200
    sources, recorder = station.telemetry, station.controller
    state = client.get("/api/status").json
    assert state["control"]["return_home"]["stage"] == "WAITING_NEUTRAL"
    np.testing.assert_allclose(station.client.arm_pose, pose["arm_joint_angles_rad"])
    np.testing.assert_allclose(station.client.hand_pose, pose["hand_joint_angles_rad"])
    assert not state["control"]["arm_enabled"] and not state["control"]["avp_anchored"]
    assert action("arm").status_code == 400
    assert action("begin", instruction="correction").status_code == 400
    action("calibrate"); action("arm")
    assert action("begin", instruction="correction").json["dagger"] is True
    assert upload(client, pose).status_code == 400  # recording
    assert client.get("/").status_code == 200
    assert client.get("/api/status").json["dagger"] is True
    time.sleep(.14)
    assert action("finish").json["dagger"] is True
    assert upload(client, pose).status_code == 400  # pending confirmation
    result = action("confirm", decision="y", dagger=False)
    assert result.status_code == 200, result.json
    path = Path(result.json["saved"][0]["path"])
    assert result.json["saved"][0]["tags"] == ["dagger"]
    assert json.loads(path.with_name(path.stem + "_media").joinpath("metadata.json").read_text()) == {"episode_tags": ["dagger"], "episode_source": "reconstructed_recovery"}
    assert not result.json["dagger"]
    assert station.telemetry is sources and station.controller is recorder
    # Starting another episode without selecting a new pose must not inherit it.
    action("arm")
    assert action("begin", instruction="ordinary next").json["dagger"] is False
    time.sleep(.14); action("finish")
    result = action("confirm", decision="y")
    assert result.json["saved"][0]["tags"] == []


def test_imported_dagger_survives_i_retry_and_discard_clears_it(browser, station, pose):
    client, action = browser
    action("start"); upload(client, pose); action("calibrate"); action("arm")
    action("begin", instruction="correction"); action("disarm")
    result = action("restart")
    assert result.status_code == 200, result.json
    assert result.json["dagger"] and result.json["failure_recovery"]
    action("arm"); time.sleep(.14); action("finish")
    assert action("confirm", decision="n").json["dagger"] is False
    assert station.saved_count == 0
    # Re-selecting even the same filename is a distinct corrective episode.
    assert upload(client, pose).status_code == 200
    action("calibrate"); action("arm")
    assert action("begin", instruction="new correction").json["dagger"] is True


def test_regular_return_cancels_unconsumed_dagger_start(browser, pose):
    client, action = browser
    action("start"); upload(client, pose)
    action("return_home"); action("calibrate"); action("arm")
    assert action("begin", instruction="ordinary").json["dagger"] is False


def test_failed_begin_does_not_consume_dagger_pose(browser, station, pose, monkeypatch):
    client, action = browser
    action("start"); upload(client, pose); action("calibrate"); action("arm")
    original = station.controller.turn_on
    def fail():
        raise RuntimeError("camera temporarily stale")
    monkeypatch.setattr(station.controller, "turn_on", fail)
    assert action("begin", instruction="test").status_code == 400
    assert not station.client.control["recording_locked"]
    monkeypatch.setattr(station.controller, "turn_on", original)
    assert action("begin", instruction="test").json["dagger"] is True


def test_stop_cancels_queued_dagger_pose(tmp_path):
    bridge = OperatorBridge(tmp_path)
    now = time.monotonic_ns()
    item = {"id": "a" * 32, "command": "dagger_pose", "arguments": {},
            "issued_ns": now, "expires_ns": now + 1_000_000_000}
    bridge._normal.put(item)
    bridge._urgent.put(dict(item, id="b" * 32, command="disarm"))
    calls = []
    bridge.drain(lambda command, arguments: calls.append(command))
    assert calls == ["disarm"]


def test_custom_pose_uses_existing_sdk_and_reverts_to_defaults(pose):
    sdk = FakeSdkArm()
    arm = RM65RealBackend("fake", sdk=sdk, on_event=lambda *args: None)
    hand = Hand()
    default_arm, default_hand = np.full(6, .1), np.zeros(11)
    cycle = ReturnHomeCycle(arm, hand, default_arm, default_hand, stable_s=.02)
    arm.connect(); arm.start()
    try:
        target = DaggerPose.parse(pose)
        cycle.start(arm_target=target.arm, hand_target=target.hand, dagger_pose_id="a" * 32)
        np.testing.assert_allclose(sdk.movej_calls[-1][0], np.degrees(target.arm))
        assert sdk.movej_calls[-1][1:] == (25, 0, 0, 0)
        np.testing.assert_allclose(hand.targets[-1], target.hand)
        assert not cycle.allows_arm and not cycle.allows_calibration
        deadline = time.monotonic() + 2
        while cycle.moving and time.monotonic() < deadline:
            cycle.poll(); time.sleep(.01)
        assert cycle.stage == "WAITING_NEUTRAL", cycle.message
        assert not arm.enabled
        cycle.start()
        np.testing.assert_allclose(hand.targets[-1], default_hand)
        np.testing.assert_allclose(sdk.movej_calls[-1][0], np.degrees(default_arm))
        assert cycle.snapshot()["dagger_pose_id"] is None
    finally:
        cycle.cancel(); arm.disconnect()


@pytest.mark.parametrize("invalid", ["arm", "hand"])
def test_invalid_joint_limits_rejected_before_either_position_command(pose, invalid):
    sdk = FakeSdkArm()
    arm = RM65RealBackend("fake", sdk=sdk, on_event=lambda *args: None)
    hand = Hand()
    mapping = SG100HardwareMap()
    hand.command_limit_contract = SG100CommandLimitContract(mapping, [(-360., 360.)] * 11)
    cycle = ReturnHomeCycle(arm, hand, np.zeros(6), np.zeros(11))
    arm.connect()
    target = DaggerPose.parse(pose)
    arm_target, hand_target = list(target.arm), list(target.hand)
    if invalid == "arm": arm_target[0] = 100.
    else: hand_target[6] = .15  # simulated example's out-of-range middle_j1
    try:
        with pytest.raises(ValueError, match="限位"):
            cycle.start(arm_target=arm_target, hand_target=hand_target, dagger_pose_id="a" * 32)
        assert not hand.targets and not sdk.movej_calls
        assert cycle.stage == "IDLE" and cycle.dagger_pose_id is None
    finally:
        arm.disconnect()
