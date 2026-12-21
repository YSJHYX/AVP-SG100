"""Meta calibration with synthetic Unity records and no device connections."""

import json
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sg100_teleop.calibration import calibrate_meta, vr_calibration
from sg100_teleop.sim.run_avp_arm_hand_sim import _make_wrist_mapper, main
from sg100_teleop.tracking.meta_source import MetaWristSource


def run_script(monkeypatch, path, script):
    """Each tick drains Unity data, then polls keyboard input."""
    source = MetaWristSource("unused", 1, connection_timeout=1)
    steps = iter(script)
    buttons = ""
    wire_id = 0

    def get_latest():
        nonlocal buttons, wire_id
        positions, buttons = next(steps)
        for point in positions:
            if isinstance(point, bytes):
                source._receive_line(point)
                continue
            wire_id += 1
            x, y, z = point
            # B was never pressed. The teleop pose stays clutched, but the
            # calibration samples must follow the physical controller.
            source._receive_line(f"{x},{y},{z},0,0,0,1,0,0,{wire_id},{wire_id/72}".encode())
        return source._latest

    source.get_latest = get_latest
    keys = SimpleNamespace(available=True, poll=lambda: buttons)
    monkeypatch.setattr(calibrate_meta, "time", SimpleNamespace(
        monotonic_ns=time.monotonic_ns, sleep=lambda _: None,
    ))
    return calibrate_meta.run_calibration(source, keys, path)


def test_paused_raw_position_calibration_and_translation_only(monkeypatch, tmp_path):
    origin = np.array([.4, -.3, 1.2])
    rotation = Rotation.from_euler("z", 35, degrees=True).as_matrix()
    steps = []
    for point in (origin, *(origin + .12 * axis for axis in rotation)):
        steps.append(([point], "\r"))
        steps.extend([([point], "")] * 40)
    steps.append(([], "y"))
    path = tmp_path / "meta.json"
    assert run_script(monkeypatch, path, steps)
    result = vr_calibration.load_calibration(path)
    np.testing.assert_allclose(result.rotation_vr_to_robot, rotation, atol=1e-12)

    # A nonidentity YAML orientation must not double-rotate the XYZ mapping.
    basis = Rotation.from_euler("y", 20, degrees=True).as_matrix()
    config = SimpleNamespace(translation_scale=1., avp_to_tcp_local_rotation=basis)
    meta = _make_wrist_mapper(config, result)
    avp = _make_wrist_mapper(config)
    controller, tcp = np.eye(4), np.eye(4)
    controller[:3, 3] = origin
    tcp[:3, 3] = [.3, .2, .1]
    for mapper in (meta, avp):
        mapper.calibrate(controller, tcp)
        np.testing.assert_allclose(mapper.map(controller), tcp, atol=1e-12)
    controller[:3, 3] += .12 * rotation[0]
    controller[:3, :3] = Rotation.from_euler("x", 15, degrees=True).as_matrix()
    np.testing.assert_allclose(meta.map(controller)[:3, 3], [.42, .2, .1], atol=1e-12)
    np.testing.assert_allclose(avp.map(controller)[:3, 3], tcp[:3, 3] + basis @ (.12 * rotation[0]))
    np.testing.assert_allclose(meta.map(controller)[:3, :3], avp.map(controller)[:3, :3])


def test_cached_frames_and_lost_tracking_cannot_complete_capture(monkeypatch, tmp_path, capsys):
    path = tmp_path / "previous.json"
    path.write_bytes(b"preserve")
    point = [.1, .2, .3]
    lost = b"#VR_INPUT_INVALID position_source_is_not_right_touch"
    steps = [([point], "\r")] + [([point], "")] * 39
    steps += [([], "")] * 50
    steps += [([lost, point], "y"), ([], "\x1b")]
    assert not run_script(monkeypatch, path, steps)
    text = capsys.readouterr().out
    assert "采样成功" not in text and "跟踪中断" in text
    assert path.read_bytes() == b"preserve"


def test_meta_default_and_invalid_calibration_rejected_before_start(tmp_path, monkeypatch, capsys):
    path = vr_calibration.default_calibration_path()
    saved = vr_calibration.load_calibration(path)
    assert np.linalg.det(saved.rotation_vr_to_robot) == pytest.approx(1.)
    data = json.loads(path.read_text(encoding="utf-8"))
    data["input_frame"] = "other_sender"
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(data), encoding="utf-8")
    monkeypatch.setattr(MetaWristSource, "start", lambda self: pytest.fail("unexpected TCP connection"))
    with pytest.raises(SystemExit) as error:
        main(["--arm-source", "meta", "--hand-source", "g7", "--glove-port", "unused",
              "--meta-calibration", str(bad), "--arm-backend", "sim", "--hand-backend", "sim"])
    assert error.value.code == 2
    assert "calibration input frame" in capsys.readouterr().err
