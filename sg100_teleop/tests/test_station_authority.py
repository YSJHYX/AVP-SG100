import json
import multiprocessing
import os
from pathlib import Path
import time

import pytest

from sg100_teleop.control.station_authority import BOOT, StationLease, identity
from sg100_teleop.web_ui.app import create_app
from sg100_teleop.web_ui.runtime import Workstation


@pytest.fixture
def root(tmp_path):
    (tmp_path / "lock").touch()
    (tmp_path / "state.json").write_text(json.dumps({"boot": BOOT, "state": "idle"}))
    return tmp_path


def sender(root, pipe, fault, pi_repo):
    import sys
    sys.path.insert(0, pi_repo)
    from scripts.biyi_real.runtime import ActionChunkBuffer
    import numpy as np
    lease = StationLease(root, "inference")
    chunk = ActionChunkBuffer()
    chunk.install_initial(np.zeros((50, 17)))
    class Device:
        def close_ingress(self):
            self.closed = True
            return self.closed
        def stop_sender_and_discard(self):
            chunk.discard()
            return self.closed and not chunk.ready
        def request_stop(self):
            if fault == "kill":
                pipe.send("draining")
                time.sleep(30)
            return True
        def confirm_fresh_standstill(self):
            return fault != "moving"
        def release_and_confirm(self):
            return fault != "open_device"
    pipe.send("active")
    recipient = pipe.recv()
    try:
        pipe.send(lease.handoff(recipient, Device()))
    except RuntimeError as exc:
        pipe.send(str(exc))
    finally:
        lease.close()


@pytest.fixture
def launch(root):
    processes = []
    def start(fault):
        pi = os.environ.get("BIYI_INFERENCE_REPO")
        if not pi:
            pytest.skip("requires paired local inference checkout")
        ctx = multiprocessing.get_context("spawn")
        parent, child = ctx.Pipe()
        process = ctx.Process(target=sender, args=(root, child, fault, pi))
        process.start()
        processes.append(process)
        child.close()
        assert parent.poll(15) and parent.recv() == "active"
        return process, parent
    yield start
    for process in processes:
        if process.is_alive():
            process.kill()
        process.join(5)


@pytest.mark.parametrize("fault", ["kill", "moving", "open_device", "stale", "reboot", "lost"])
def test_restarts_do_not_restore_authority(root, launch, fault):
    process, pipe = launch(fault)
    with pytest.raises(BlockingIOError):
        StationLease(root, "avp")
    pipe.send(identity())
    assert pipe.poll(5)
    result = pipe.recv()
    if fault == "kill":
        assert result == "draining"
        process.kill()
    process.join(5)
    if fault in ("stale", "reboot", "lost"):
        state = json.loads((root / "state.json").read_text())
        if fault == "lost":
            (root / "state.json").unlink()
        else:
            if fault == "stale":
                state["issued"] -= 6_000_000_000
            else:
                state["boot"] = "old boot"
            (root / "state.json").write_text(json.dumps(state))
    for role, token in [("inference", None), ("avp", result)]:
        with pytest.raises((RuntimeError, FileNotFoundError)):
            StationLease(root, role, ticket=token)


def test_transfer_to_web_workbench_without_motion_or_preroll(root, launch):
    import re
    station = Workstation(root / "config", demo=True, demo_interlock=root)
    station.config.output_dir = str(root / "captures")
    client = create_app(station).test_client()
    token = re.search(rb'name="workbench-token" content="([^"]+)"',client.get("/").data)[1].decode()
    def post(action, **fields):
        return client.post("/api/action", json=dict(action=action, **fields),headers={"X-Workbench-Token":token})
    process, pipe = launch(None)
    try:
        assert post("takeover", scene_safe=True).status_code == 400
        pipe.send(identity())
        assert pipe.poll(5)
        receipt = pipe.recv()
        process.join(5)
        with pytest.raises(RuntimeError):
            StationLease(root, "inference")
        assert post("takeover", scene_safe=True).status_code == 200
        assert post("takeover_enable", scene_safe=True, instruction="align").status_code == 200
        assert not list((root / "captures").rglob("*.jpg"))
        assert post("takeover_step", delta=.01).json["frames"] == 1
        assert post("disarm").status_code == 200
        with pytest.raises(RuntimeError):
            StationLease(root, "avp", ticket=receipt)
    finally:
        station.emergency_cleanup()


def contend(root, role, barrier, pipe):
    barrier.wait(timeout=10)
    try:
        lease = StationLease(root, role)
    except (RuntimeError, BlockingIOError):
        pipe.send(False)
    else:
        pipe.send(True)
        pipe.recv()
        lease.close()


def test_simultaneous_cli_claims_allow_one_owner(root):
    ctx = multiprocessing.get_context("spawn")
    barrier = ctx.Barrier(2)
    children = []
    for role in ("inference", "avp"):
        parent, child = ctx.Pipe()
        proc = ctx.Process(target=contend, args=(root, role, barrier, child))
        proc.start()
        child.close()
        children.append((proc, parent))
    try:
        assert all(pipe.poll(15) for _, pipe in children)
        won = [pipe.recv() for _, pipe in children]
        assert sum(won) == 1
        children[won.index(True)][1].send("exit")
    finally:
        for proc, pipe in children:
            proc.join(2)
            if proc.is_alive():
                proc.kill()
                proc.join(5)
            pipe.close()
    with pytest.raises(RuntimeError):
        StationLease(root, "avp")


def test_offer_cannot_be_used_by_different_recipient(root, launch):
    process, pipe = launch(None)
    # Bind to the sender (which then exits), not the trying receiver.
    from sg100_teleop.control.station_authority import identity
    assert not identity().startswith(f"{process.pid}:")
    pipe.send(f"{process.pid}:test")
    ticket = pipe.recv()
    process.join(5)
    with pytest.raises(RuntimeError, match="credential"):
        StationLease(root, "avp", ticket=ticket)
