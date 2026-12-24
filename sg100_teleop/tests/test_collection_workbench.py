"""Offline integration: real RAW writer + demo sources; never opens hardware."""
from __future__ import annotations

import json
from pathlib import Path
import re
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from sg100_teleop.camera.realsense_camera import RealSenseCamera
from sg100_teleop.sim.run_avp_arm_hand_sim import disarm_real_command_authority, shutdown_real_devices
from sg100_teleop.web_ui import runtime
from sg100_teleop.web_ui.app import create_app
from sg100_teleop.web_ui.channel import ControlClient, OperatorBridge, write_json
from sg100_teleop.web_ui.runtime import StationConfig, Workstation


@pytest.fixture
def station(tmp_path):
    value = Workstation(tmp_path / "station.json", demo=True, settle_seconds=.1)
    value.config.output_dir = str(tmp_path / "data")
    yield value
    value.emergency_cleanup()


@pytest.fixture
def browser(station):
    app = create_app(station)
    app.testing = True
    client = app.test_client()
    page = client.get("/")
    token = re.search(rb'name="workbench-token" content="([^"]+)"', page.data).group(1).decode()
    def action(name, **arguments):
        return client.post("/api/action", json={"action": name, **arguments}, headers={"X-Workbench-Token": token})
    return client, action


def test_page_refresh_and_status_never_initialize_hardware(browser, station):
    client, _ = browser
    for _ in range(3):
        assert client.get("/").status_code == 200
        assert client.get("/api/status").json["recording_state"] == "STOPPED"
    assert station.controller is None and station.process is None


def test_commands_require_local_origin_and_page_token(browser):
    client, _ = browser
    assert client.post("/api/action", json={"action": "start"}).status_code == 403
    assert client.get("/", headers={"Host": "evil.example"}).status_code == 403
    assert client.post("/api/action", json={"action": "start"}, headers={"Origin": "https://evil.example"}).status_code == 403


def test_record_finish_replay_save_uses_existing_raw_contract(browser, station):
    client, action = browser
    assert action("start").status_code == 200
    assert action("begin", instruction="motor placement").status_code == 400
    assert action("calibrate").status_code == 200
    assert action("arm").status_code == 200
    assert action("mode", mode="two_finger").json["control"]["mode"] == "two_finger"
    assert action("begin", instruction="motor placement").status_code == 200
    assert action("calibrate").status_code == 400
    time.sleep(.12)
    ended = action("finish")
    assert ended.status_code == 200, ended.json
    assert ended.json["recording_state"] == "PENDING_CONFIRMATION"
    assert ended.json["control"]["arm_enabled"] is False
    assert ended.json["quality"]["quality"] == "PASS", ended.json["quality"]
    assert client.get("/api/media/pending/head/1.jpg").data[:2] == b"\xff\xd8"
    assert client.get("/api/media/pending/right_wrist/1.jpg").status_code == 200
    saved = action("confirm", decision="y", dagger=True)
    assert saved.status_code == 200, saved.json
    assert saved.json["saved_count"] == 1
    path = Path(saved.json["saved"][0]["path"])
    with np.load(path, allow_pickle=False) as data:
        assert data["language_instruction"].item() == "motor placement"
        assert data["robot_qcmd_17d_rad"].shape[1] == 17
        assert not data["training_ready"].item()
        assert data["camera_modalities"].item() == "rgb"
    metadata = json.loads(path.with_name(path.stem + "_media").joinpath("metadata.json").read_text())
    assert metadata == {"episode_source": "clean_demo", "episode_tags": ["dagger"]}
    assert action("close").status_code == 200


def test_finish_order_waits_between_disarm_and_off(station, monkeypatch):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("test")
    events = []
    original_request, original_off = station.client.request, station.controller.turn_off
    def request(command, **arguments):
        events.append(command)
        return original_request(command, **arguments)
    def off():
        events.append("off")
        return original_off()
    def sleep(seconds):
        events.append(("settle", seconds))
    monkeypatch.setattr(station.client, "request", request)
    monkeypatch.setattr(station.controller, "turn_off", off)
    monkeypatch.setattr("sg100_teleop.web_ui.runtime.time.sleep", sleep)
    station.finish()
    assert events[:3] == ["disarm", ("settle", .1), "off"]


def test_stop_failure_still_ends_recording_and_reports_unconfirmed(station, monkeypatch):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("test")
    original = station.client.request
    def request(command, **arguments):
        if command == "disarm":
            raise OSError("simulated stop failure")
        return original(command, **arguments)
    monkeypatch.setattr(station.client, "request", request)
    with pytest.raises(RuntimeError, match="停止未确认"):
        station.finish()
    assert station.controller.state.value == "PENDING_CONFIRMATION"


def test_retry_discards_only_pending_and_adds_recovery_tag(station):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("task")
    old = station.controller.pending_dir
    with pytest.raises(RuntimeError, match="停止遥操"):
        station.restart()
    station.control("disarm")
    station.restart()
    assert not old.exists()
    assert station.controller.failure_recovery
    station.control("arm")
    time.sleep(.1)
    station.finish()
    station.confirm("y", dagger=True)
    assert station.saved[0]["tags"] == ["failure_recovery", "dagger"]
    path = Path(station.saved[0]["path"])
    assert json.loads(path.with_name(path.stem + "_media").joinpath("metadata.json").read_text())["episode_tags"] == ["failure_recovery", "dagger"]
    assert station.controller.next_episode_index == 1


def test_failed_quality_cannot_be_saved_in_ui(station):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("test")
    station.controller.turn_off()
    assert station.controller.validation_report.quality == "FAIL"
    with pytest.raises(RuntimeError, match="检查失败"):
        station.confirm("y")
    station.confirm("n")
    assert station.controller.next_episode_index == 0


def test_camera_staleness_blocks_on_and_ready(station):
    station.start()
    head = station.cameras["head"]
    old = head.frames[-1]
    from dataclasses import replace
    head.frames.clear()
    head.frames.append(replace(old, host_receive_monotonic_ns=time.monotonic_ns()-5_000_000_000))
    # Freeze the demo producer without changing the source readiness interface.
    station.telemetry._stop.set(); station.telemetry.thread.join(1)
    head.frames.clear(); head.frames.append(replace(old, host_receive_monotonic_ns=time.monotonic_ns()-5_000_000_000))
    assert station.snapshot()["cameras"]["head"]["ready"] is False
    with pytest.raises(RuntimeError):
        station.controller.turn_on()


def test_real_camera_ready_is_not_ever_seen_a_frame(station):
    from dataclasses import replace
    station.start()
    camera = RealSenseCamera(role="head", serial="offline", expected_model="RealSense D455", enable_depth=False)
    camera._ring.append(station.cameras["head"].frames[-1])
    assert camera.ready
    camera._ring[-1] = replace(camera._ring[-1], host_receive_monotonic_ns=time.monotonic_ns()-1_000_000_000)
    assert not camera.ready


def test_preview_is_jpeg_from_same_capture_source(browser, station):
    client, action = browser
    action("start")
    response = client.get("/stream/head", buffered=False)
    try:
        item = next(response.response)
        assert b"Content-Type: image/jpeg" in item and b"\xff\xd8" in item
        assert station.preview.cameras["head"] is station.controller.head_camera
    finally:
        response.close()


def test_reference_and_media_routes_do_not_expose_arbitrary_files(browser):
    client, action = browser
    action("start")
    assert action("reference").status_code == 200
    assert client.get("/api/reference.jpg").data.startswith(b"\xff\xd8")
    assert client.get("/api/media/unknown/head/0.jpg").status_code == 404
    assert client.get("/api/media/pending/evil/0.jpg").status_code == 404


def test_second_start_and_pending_close_are_rejected(browser):
    _, action = browser
    assert action("start").status_code == 200
    assert action("start").status_code == 400
    action("calibrate"); action("arm"); action("begin", instruction="task")
    assert action("close").status_code == 400


def test_hand_failure_does_not_skip_arm_disable_or_stop():
    calls = []
    def broken(value):
        calls.append("hand"); raise OSError("hand transport unavailable")
    hand = SimpleNamespace(enabled=True, set_enabled=broken)
    arm = SimpleNamespace(enabled=True, set_enabled=lambda v: calls.append("arm-disable"), stop_smooth=lambda: calls.append("arm-stop"))
    with pytest.raises(RuntimeError, match="hand transport"):
        disarm_real_command_authority(arm, hand)
    assert calls == ["hand", "arm-disable", "arm-stop"]


def test_arm_disable_failure_does_not_skip_stop():
    calls = []
    def broken(value):
        raise OSError("disable failed")
    arm = SimpleNamespace(enabled=True, set_enabled=broken, stop_smooth=lambda: calls.append("stop"))
    with pytest.raises(RuntimeError, match="disable failed"):
        disarm_real_command_authority(arm)
    assert calls == ["stop"]


def test_ipc_roundtrip_and_expiry(tmp_path):
    bridge = OperatorBridge(tmp_path); bridge.start()
    client = ControlClient(tmp_path)
    done = threading.Event()
    def pump():
        while not done.wait(.005):
            bridge.drain(lambda command, arguments: {"command": command, **arguments})
    thread = threading.Thread(target=pump); thread.start()
    try:
        assert client.request("mode", mode="pinch") == {"command": "mode", "mode": "pinch"}
    finally:
        done.set(); thread.join(); bridge.close()
    with pytest.raises(TimeoutError):
        client.request("arm", timeout=.02)
    assert not list(tmp_path.glob("request_*.json"))


def test_priority_stop_cancels_queued_arm_and_old_keyboard_a(tmp_path):
    bridge = OperatorBridge(tmp_path)
    now = time.monotonic_ns()
    arm = {"id":"a"*32,"command":"arm","arguments":{},"issued_ns":now,"expires_ns":now+2_000_000_000}
    stop = dict(arm, id="b"*32, command="disarm")
    bridge._normal.put(arm); bridge._urgent.put(stop); bridge.key(ord("A"))
    events = []
    bridge.drain(lambda command, arguments: events.append(command))
    bridge.drain_keys(events.append)
    assert events == ["disarm"]
    receipts = [bridge._receipts.get(), bridge._receipts.get()]
    assert receipts[1][1]["ok"] is False


def test_workstation_config_rejects_unknown_and_ambiguous_values():
    with pytest.raises(ValueError, match="JSON 对象"):
        StationConfig.parse([])
    with pytest.raises(ValueError):
        StationConfig.parse({"origin_position": "false"})
    with pytest.raises(ValueError, match="shell_command"):
        StationConfig.parse({"shell_command": "untrusted"})


def test_workstation_reports_incompatible_tracking_config_without_overwriting_it(tmp_path):
    path = tmp_path / "station.json"
    original = json.dumps({"hand_source": "g7", "arm_source": "meta", "meta_hand": "rightHand"})
    path.write_text(original)
    with pytest.raises(ValueError, match="arm_source, hand_source, meta_hand.*Vision Pro"):
        Workstation(path)
    assert path.read_text() == original


@pytest.fixture
def calibration_dir(tmp_path, monkeypatch):
    directory = tmp_path / "config"
    directory.mkdir()
    default = "avp_right_calibration.yaml"
    profile = (runtime.CALIBRATION_DIR / default).read_text()
    (directory / default).write_text(profile)
    (directory / "张三.yml").write_text(profile)
    (directory / "avp_right_calibration_glove.yaml").write_text(profile.replace("apple_vision_pro", "humanhand_g7"))
    (directory / "left.yaml").write_text(profile.replace("hand: right", "hand: left"))
    (directory / "legacy.yaml").write_text(profile.replace("schema_version: 3", "schema_version: 1"))
    (directory / "bad.yaml").write_text("metadata: [")
    (directory / "external.yaml").symlink_to(runtime.CALIBRATION_DIR / default)
    monkeypatch.setattr(runtime, "CALIBRATION_DIR", directory)
    return directory


def test_select_calibration_persists_without_opening_devices(calibration_dir, station, browser):
    client, action = browser
    assert runtime.avp_calibration_files() == ["avp_right_calibration.yaml", "张三.yml"]
    page = client.get("/").get_data(as_text=True)
    assert 'name="calibration_file"' in page and "张三.yml" in page
    assert "glove.yaml" not in page
    assert StationConfig.parse({}).calibration_file == "avp_right_calibration.yaml"
    before = client.get("/api/status").json["config"]
    assert action("select_calibration", calibration_file="张三.yml").status_code == 200
    expected = {**before, "calibration_file": "张三.yml"}
    assert json.loads(station.config_path.read_text()) == expected
    assert Workstation(station.config_path).snapshot()["config"] == expected
    assert station.controller is None and station.process is None
    assert action("start").status_code == 200
    assert action("select_calibration", calibration_file="avp_right_calibration.yaml").status_code == 400
    assert station.config.calibration_file == "张三.yml"


def test_invalid_or_removed_profile_cannot_start_or_replace_selection(calibration_dir, tmp_path):
    station = Workstation(tmp_path / "station.json")
    station.configure({"calibration_file": "张三.yml"})
    saved = station.config_path.read_bytes()
    for name in ("../config/张三.yml", str(calibration_dir / "张三.yml"), "external.yaml",
                 "bad.yaml", "avp_right_calibration_glove.yaml", "absent.yaml", ""):
        with pytest.raises(ValueError, match="标定文件"):
            station.configure({"calibration_file": name})
        assert station.config.calibration_file == "张三.yml"
        assert station.config_path.read_bytes() == saved
    (calibration_dir / "张三.yml").unlink()
    reopened = Workstation(station.config_path)
    assert create_app(reopened).test_client().get("/").status_code == 200
    with pytest.raises(ValueError, match="标定文件"):
        reopened.start()
    assert reopened.telemetry is None and reopened.process is None
    reopened.select_calibration("avp_right_calibration.yaml")
    assert reopened.config.calibration_file == "avp_right_calibration.yaml"


def test_selected_calibration_reaches_worker(calibration_dir, tmp_path, monkeypatch):
    monkeypatch.setattr(runtime, "ROOT", tmp_path)
    monkeypatch.setattr("sg100_teleop.camera.realsense_camera.RealSenseCamera", Mock())
    monkeypatch.setattr("sg100_teleop.telemetry.teleop_telemetry.TeleopTelemetrySubscriber", Mock())
    for name in ("PreviewHub", "EpisodeController", "ControlClient", "subprocess"):
        monkeypatch.setattr(runtime, name, Mock())
    station = Workstation(tmp_path / "station.json")
    station.configure({"head_serial": "head", "wrist_serial": "wrist", "calibration_file": "张三.yml"})
    try:
        station.start()
        command = runtime.subprocess.Popen.call_args.args[0]
        assert command[command.index("--calibration") + 1] == str(calibration_dir / "张三.yml")
    finally:
        station.emergency_cleanup()


def test_priority_stop_available_while_other_request_is_busy(browser, station):
    _, action = browser
    action("start"); action("calibrate"); action("arm")
    with station.operation_lock:
        assert action("mode", mode="claw").status_code == 409
        response = action("disarm")
        assert response.status_code == 200
        assert response.json["control"]["arm_enabled"] is False


def test_cleanup_attempts_both_devices_and_disconnect_after_hand_sdk_error():
    calls = []
    def fail():
        calls.append("hand-stop"); raise OSError("hand failure")
    hand = SimpleNamespace(stop=fail, disconnect=lambda: calls.append("hand-disconnect"))
    arm = SimpleNamespace(set_enabled=lambda _: calls.append("arm-disable"),
                          stop_smooth=lambda: calls.append("arm-stop"),
                          disconnect=lambda: calls.append("arm-disconnect"))
    with pytest.raises(RuntimeError, match="hand failure"):
        shutdown_real_devices(arm, hand)
    assert calls == ["arm-disable", "arm-stop", "hand-stop", "hand-disconnect", "arm-disconnect"]


def test_parent_exit_requests_control_loop_shutdown(tmp_path, monkeypatch):
    bridge = OperatorBridge(tmp_path, parent_pid=-1)
    bridge.start()
    try:
        deadline = time.monotonic() + 1
        while not bridge.exit_requested and time.monotonic() < deadline:
            time.sleep(.005)
        assert bridge.exit_requested
    finally:
        bridge.close()


def test_failed_restart_unlocks_calibration_when_recorder_returns_ready(station, monkeypatch):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("test")
    station.control("disarm")
    def fail_restart():
        station.controller.abort_pending()
        raise RuntimeError("新帧等待超时")
    monkeypatch.setattr(station.controller, "restart_recording", fail_restart)
    with pytest.raises(RuntimeError, match="新帧"):
        station.restart()
    assert station.controller.state.value == "READY"
    assert station.client.control["recording_locked"] is False
    station.control("calibrate")


def test_restart_with_lost_anchor_preserves_attempt_and_explains_recovery(station):
    station.start(); station.control("calibrate"); station.control("arm"); station.begin("test")
    station.control("disarm")
    pending = station.controller.pending_dir
    station.client.control["avp_anchored"] = False
    with pytest.raises(RuntimeError, match="结束并丢弃"):
        station.restart()
    assert station.controller.pending_dir == pending and pending.exists()
    assert station.controller.state.value == "RECORDING"


def test_takeover_refuses_before_default_origin_start(browser, station):
    client, action = browser
    assert station.config.origin_position is True
    assert '从当前状态接管并录制' in client.get('/').get_data(as_text=True)
    result = action("takeover", released=True, safe=True, origin_position=False)
    assert result.status_code == 400
    assert "控制权" in result.json["error"]
    assert station.controller is None and station.client is None and station.process is None
    assert not station.config.output_path().exists()


def test_takeover_corrections_web_roundtrip(browser, station, monkeypatch):
    client, action = browser
    assert action("takeover", scene_safe=True).json["takeover_stage"] == "neutral"
    commands = []
    request = station.client.request
    def record(command, **kwargs):
        commands.append(command)
        return request(command, **kwargs)
    monkeypatch.setattr(station.client, "request", record)
    assert action("arm").status_code == 400
    assert action("return_home").status_code == 400
    enabled = action("takeover_enable", scene_safe=True, instruction="align")
    assert enabled.status_code == 200, enabled.json
    assert enabled.json["frames"] == 0
    assert not list(station.controller.pending_dir.rglob("*.jpg"))
    for index in range(4):
        time.sleep(.033)
        step = action("takeover_step", delta=.01)
        assert step.status_code == 200, step.json
        assert step.json["frames"] == index + 1
    ended = action("finish")
    assert ended.json["frames"] == 4
    assert ended.json["quality"]["quality"] != "FAIL", ended.json["quality"]
    saved = action("confirm", decision="y", dagger=False)
    assert saved.status_code == 200, saved.json
    path = Path(saved.json["saved"][0]["path"])
    assert saved.json["saved"][0]["episode_source"] == "online_takeover"
    assert commands == ["calibrate", "recording_lock", "arm", "disarm", "recording_lock"]
    with np.load(path) as data:
        np.testing.assert_allclose(data["robot_qcmd_17d_rad"][:,0], [.01,.02,.03,.04])
        np.testing.assert_allclose(data["robot_qpos_17d_rad"][:,0], [0,.01,.02,.03])
        assert not data["training_ready"].item()


@pytest.mark.parametrize("failure", ["stale", "writer", "anchor"])
def test_takeover_refuses_enable_on_failure(browser, station, monkeypatch, failure):
    _, action = browser
    action("takeover", scene_safe=True)
    source = station.client
    calls = []
    original = source.request
    def request(command, **kwargs):
        calls.append(command)
        if failure == "anchor" and command == "calibrate":
            return source.snapshot()
        return original(command, **kwargs)
    monkeypatch.setattr(source, "request", request)
    if failure == "stale":
        monkeypatch.setattr(source, "latest", lambda: {"arm_qpos_timestamp_ns": 1})
    if failure == "writer":
        def fail(instruction):
            raise OSError("writer failed")
        monkeypatch.setattr(station.controller, "prepare_corrections", fail)
    assert action("takeover_enable", scene_safe=True, instruction="align").status_code == 400
    assert "arm" not in calls and "disarm" in calls
    assert station.client is None
    assert not list(station.config.output_path().rglob("*.jpg"))


def test_real_takeover_cannot_be_authorized_from_web(browser, station):
    _, action = browser
    station.demo = False
    assert action("takeover", scene_safe=True, released=True, model_stopped=True).status_code == 400
    assert station.client is None and station.process is None


def test_takeover_raw_curated_manifest(browser, station, tmp_path):
    from sg100_teleop.data_collection.build_curated_episode import build_curated_episode
    from sg100_teleop.data_collection.training_manifest import episode_manifest
    _, action = browser
    action("takeover", scene_safe=True)
    action("takeover_enable", scene_safe=True, instruction="align")
    for pause in (.01,.01,.14,.01):
        time.sleep(pause)
        assert action("takeover_step", delta=.01).status_code == 200
    action("finish")
    saved = action("confirm", decision="y")
    assert saved.status_code == 200, saved.json
    path = Path(saved.json["saved"][0]["path"])
    result = build_curated_episode(path, tmp_path / "curated")
    assert result.report["invalid_reason_counts"]["HUMAN_CORRECTION_BOUNDARY"] >= 1
    manifest = episode_manifest(result.episode_dir, 2)
    assert manifest["episode_source"] == "online_takeover"
    assert manifest["window_start_ranges"] == [] and not manifest["training_ready"]


def test_failed_first_correction_discards_candidate_without_applying(browser, station, monkeypatch):
    _, action = browser
    action("takeover", scene_safe=True)
    action("takeover_enable", scene_safe=True, instruction="align")
    sources = station.client
    def fail(*args):
        raise OSError("simulated disk fault")
    monkeypatch.setattr(station.controller.media_writer, "_write_frame", fail)
    assert action("takeover_step", delta=.01).status_code == 400
    assert sources.arm_pose[0] == 0 and not sources.control["arm_enabled"]
    assert not list(station.config.output_path().iterdir())


def test_occupied_station_rejects_takeover(browser, station):
    _, action = browser
    action("start")
    owner = station.client
    assert action("takeover", scene_safe=True).status_code == 400
    assert owner is station.client and not owner.control["arm_enabled"]
