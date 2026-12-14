"""Opt-in offline integration using the external repo's synthetic fixtures only."""
import importlib.util
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

from sg100_teleop.tools.lerobot_episode_sources import episode_sources


def fixture_at(path, name, *args):
    spec = importlib.util.spec_from_file_location("external_fixture", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return getattr(module, name).__wrapped__(*args)


def capture_demo(root):
    from sg100_teleop.data_collection.build_curated_episode import build_curated_episode
    import re
    from sg100_teleop.web_ui.app import create_app
    from sg100_teleop.web_ui.runtime import Workstation

    station = Workstation(root / "config", demo=True)
    station.config.output_dir = str(root / "raw")
    client = create_app(station).test_client()
    token = re.search(rb'name="workbench-token" content="([^"]+)"', client.get("/").data)[1].decode()
    def action(command, **fields):
        result = client.post("/api/action", json={"action": command, **fields}, headers={"X-Workbench-Token": token})
        assert result.status_code == 200, result.json
    try:
        action("takeover", scene_safe=True)
        action("takeover_enable", scene_safe=True, instruction="Align the simulated part.")
        assert not list(root.rglob("*.jpg"))
        for delta in (.01, -.01, .01, .01):
            time.sleep(.025)
            action("takeover_step", delta=delta)
        action("finish")
        action("confirm", decision="y")
        raw = Path(station.saved[0]["path"])
        result = build_curated_episode(raw, root / "curated")
        import numpy as np
        with np.load(result.episode_dir / "trajectory.npz") as data:
            np.testing.assert_allclose(data["robot_qcmd_17d_rad"][:, 0], [.01, 0., .01])
            np.testing.assert_allclose(data["robot_qpos_17d_rad"][:, 0], [0., .01, 0.])
    finally:
        station.emergency_cleanup()


def test_actual_export_and_openpi_reader(tmp_path):
    if "VLA_EXPORT_REPO" not in os.environ:
        pytest.skip("requires the local external exporter and its audited interpreter")
    from vla_data.export import export_lerobot
    from vla_data.export.plan import make_plan
    from vla_data.export.runtime import worker_call

    tests = Path(os.environ["VLA_EXPORT_REPO"]) / "tests"
    fixture = fixture_at(tests / "conftest.py", "curated_v1_episode", tmp_path)
    tree = fixture_at(tests / "export/conftest.py", "export_tree", fixture, tmp_path)
    capture_root = tmp_path / "workbench"
    subprocess.run([os.environ["AVP_TEST_PYTHON"], __file__, str(capture_root)], check=True)
    captured = capture_root / "curated/episode_000000"
    destination = tree.curated / captured.name
    # Replace only the synthetic fixture in pytest's private temporary tree.
    shutil.rmtree(destination)
    shutil.copytree(captured, destination)
    sources = ["online_takeover", "clean_demo", "reconstructed_recovery"]
    for path, source in zip(sorted(tree.curated.glob("*/metadata.json")), sources, strict=True):
        metadata = json.loads(path.read_text())
        if source == "online_takeover":
            assert metadata["episode_source"] == source and metadata["capture_source"] == "offline_demo"
            assert not metadata["hardware_execution"] and not metadata["training_ready"]
        else:
            from PIL import Image
            metadata["episode_source"] = source
            for frame in path.parent.glob("media/*/rgb/*.jpg"):
                with Image.open(frame) as image:
                    resized = image.resize((640, 480))
                resized.save(frame)
        path.write_text(json.dumps(metadata))
    tree.refresh()
    python = os.environ["VLA_LEROBOT_PYTHON"]
    export_lerobot(tree.manifest, tree.output, lerobot_python=python)
    rows = list(episode_sources(tree.output))
    assert {r["episode_source"] for r in rows} == set(sources)
    evidence = worker_call("openpi", {"plan": make_plan(tree.manifest), "output_root": str(tree.output)}, python)
    assert len(evidence["runs"]) == len(rows)
    assert all(r["boundary_safe"] for r in evidence["runs"])


if __name__ == "__main__":
    import sys
    capture_demo(Path(sys.argv[1]))
