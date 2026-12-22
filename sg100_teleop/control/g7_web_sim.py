"""Simulation-only single sender and RAW recorder. Never imports a hardware SDK.

python -m sg100_teleop.control.g7_web_sim --socket /tmp/private/runner.sock --raw /tmp/private/raw
The private directory must exist, be owned by this user and have mode 0700.
"""
import argparse
import json
import os
from pathlib import Path
import secrets
import socketserver
import threading
import time
from types import SimpleNamespace

import numpy as np
from sg100_teleop.control.g7_intervention import Feedback, OfflineIntervention, MODE_KEYS, expert_mask
from sg100_teleop.control.grasp_mode import GraspMode, GraspModeController, PINCH_ACTIVE_JOINTS, CLAW_GRIPPER_ACTIVE_JOINTS
from sg100_teleop.run_hand_teleop import DirectHandController
from sg100_teleop.robot.sg100_driver import SG100HardwareMap
from sg100_teleop.tracking.g7_source import G7HandSource
from sg100_teleop.tracking.hand_source import HandInputSample

PROTOCOL = "g7-dagger-sim-v1"
# Same declared domains as the AVP RAW v4 line: the hand action is SDK-user radians
# (converted once here by F_cmd, the outbound hardware map); the state stays canonical.
MANIFEST = {"source": "online_takeover", "input_source": "g7", "simulation": True,
            "training_ready": False, "label_contract": "hand_only", "arm_expert": False,
            "coordinate_mapping": "canonical_to_sdk_user", "robot_qcmd_hand_domain": "sdk_user_rad",
            "state_hand_domain": "canonical_rad", "policy_state_hand_domain": "sdk_user_rad",
            "arm_effective_source": "simulated_sender"}


class SimG7(G7HandSource):
    def __init__(self):
        self.frame = None

    def poll(self):
        return self.frame


class Runner:
    """The request layer of a takeover runner. By default everything it drives is simulated.

    ``source``, ``controller`` and ``home`` let a runner that is not simulated (the live one
    in pi05-g7-web) reuse the ownership, sequence and latch rules without the fake sender.
    """

    def __init__(self, raw, *, missing_g7=False, recorder_failure=False, start_thread=True,
                 source=None, controller=None, home=None):
        self.raw = Path(raw)
        self.missing_g7 = missing_g7
        self.recorder_failure = recorder_failure
        self.lock = threading.RLock()
        self.source = SimG7() if source is None else source
        self.controller = DirectHandController(
            SimpleNamespace(convert=lambda x: SimpleNamespace(index_flexion=x)),
            SimpleNamespace(retarget=lambda x: np.zeros(11)), None) if controller is None else controller
        self.home = np.zeros(6) if home is None else np.asarray(home, dtype=np.float64).copy()
        hand = GraspModeController(initial_mode=GraspMode.PINCH).apply(
            np.zeros(11), dt_s=0, pinch_closure=.4)
        self.feedback = Feedback(0, np.r_[np.ones(6), hand], hand, GraspMode.PINCH, True, True)
        self.session = None
        self.owner = None
        self.sequence = 0
        self.stable = 0
        self.cycles = 0
        self.sends = 0
        self.writer_threads = set()
        self.applied_mode_stamp = 0
        self.applied_mode = self.feedback.mode
        self.intervention_cycles = 0
        self.arm_matches = True
        self.state = "running"
        self.error = None
        self.last_heartbeat = time.monotonic_ns()
        self.key = ""
        self.file = None
        self.arm_file = None
        self.map = SG100HardwareMap()
        self.episode = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        if start_thread:
            self.thread.start()

    def close_recording(self):
        if self.file:
            self.file.close()
            self.file = None
        if self.arm_file:
            self.arm_file.close()
            self.arm_file = None

    def loop(self):
        while not self.done.wait(1/30):
            with self.lock:
                if self.state != "running":
                    continue
                try:
                    self.tick()
                except Exception as exc:
                    self.state, self.error = "fault", str(exc)
                    self.close_recording()

    def tick(self):
        now = time.monotonic_ns()
        if self.session and self.session.phase != "finished" and now-self.last_heartbeat > 2_500_000_000:
            raise RuntimeError("Web heartbeat lost; recovery required")
        self.cycles += 1
        self.stable += 1
        self.feedback.stamp = now
        if self.feedback.mode != self.applied_mode:
            self.applied_mode_stamp = now
            self.applied_mode = self.feedback.mode
        value = .2 + min(.15, max(0, self.intervention_cycles-1)*.01)
        self.source.frame = None if self.missing_g7 else HandInputSample(value, (1,self.cycles),now)
        # Simulated fresh policy observation and full 17D output on every cycle.
        policy = np.r_[np.full(6, .001*self.cycles),np.zeros(11)]
        if self.session and self.session.finishing:
            policy[:6] = 0  # simulated policy returns home, never a UI arm command
            self.feedback.state[:6] = 0
        output = policy.copy()
        if self.session and self.session.phase != "finished":
            self.intervention_cycles += 1
            before = len(self.session.rows)
            manual = self.key == "stop"
            output = self.session.tick(now, policy, self.feedback, "" if manual else self.key)
            self.key = ""
            for row in self.session.rows[before:]:
                if self.file is None:
                    self.episode.mkdir()
                    (self.episode / "manifest.json").write_text(json.dumps(MANIFEST))
                    self.file = (self.episode / "frames.jsonl").open("x")
                    self.arm_file = (self.episode / "arm_commands.jsonl").open("x")
                sdk_hand = self.map.canonical_to_actual(output[6:])
                row = dict(row, actual_arm=policy[:6], action=np.concatenate((policy[:6], sdk_hand)),
                           policy_state=np.concatenate((row["observation"][:6],
                                                        self.map.canonical_to_actual(row["observation"][6:]))),
                           tick=self.cycles, arm_publish_stamp=now, arm_sent_stamp=now,
                           expert_mask=expert_mask(row,self.session.shape.index_of),
                           applied_mode=self.feedback.mode.value, applied_mode_stamp=self.applied_mode_stamp, handoff_session=self.owner)
                self.file.write(json.dumps(row, default=lambda a:a.tolist())+"\n")
                self.file.flush()
                # This simulated sender reports synchronously; the production loop reports
                # through ArmCommandSent one control tick later.
                self.arm_file.write(json.dumps(dict(tick=self.cycles, command_sequence=self.sends+1,
                                                    sent_monotonic_ns=now, source_timestamp_ns=now,
                                                    target_sequence=self.cycles,
                                                    q_rad=policy[:6].tolist(), limiter_input_q_rad=policy[:6].tolist()))+"\n")
                self.arm_file.flush()
            if self.session.rows and (manual or self.session.phase == "confirmed"):
                self.session.phase = "finished"
                self.close_recording()
            self.feedback.mode = self.session.shape.mode
            self.feedback.effective_hand = output[6:].copy()
            self.feedback.state[6:] = output[6:]
            # The simulated hand takes the command as it was asked: the session hears that it did.
            self.session.commit(output[6:])
        elif self.session:  # finished recorder retains current hand, no old policy hand chunk
            output[6:] = self.feedback.effective_hand
        self.arm_matches &= bool(np.array_equal(output[:6], policy[:6]))
        self.writer_threads.add(threading.get_ident())
        if len(self.writer_threads) != 1:
            raise RuntimeError("multiple sender threads")
        self.sends += 1  # the sole simulated physical sender

    def snapshot(self):
        return dict(protocol=PROTOCOL, simulation=True, live_ready=False, state=self.state,
                    phase=self.session.phase if self.session else "idle", owner=self.owner,
                    mode=self.feedback.mode.value, stable_frames=self.stable,
                    cycles=self.cycles, sends=self.sends, writers=len(self.writer_threads), arm_matches=self.arm_matches,
                    rows=len(self.session.rows) if self.session else 0, error=self.error,
                    mode_events=len(self.session.events) if self.session else 0,
                    takeover=dict(self.session.takeover) if self.session else None,
                    at_home=bool(self.session and self.session.at_home(self.feedback.state[:6])),
                    can_start=self.state=="running" and self.session is None and not self.missing_g7 and self.stable>=3,
                    can_finish=bool(self.session and self.session.rows and self.session.phase != "finished"))

    def request(self, message):
        with self.lock:
            op = message.get("op")
            if op == "status":
                self.last_heartbeat = time.monotonic_ns()
                return self.snapshot()
            if not 0 <= time.monotonic_ns() - message.get("issued", 0) <= 100_000_000:
                raise ValueError("expired IPC command")
            if op in ("stop", "emergency-stop"):
                self.state = "stopped" if op=="stop" else "estopped"
                self.key = ""
                self.close_recording()
                return self.snapshot()
            if self.state != "running":
                raise ValueError("runner safety latch is closed")
            if op == "start":
                if not self.snapshot()["can_start"] or self.recorder_failure:
                    raise ValueError("G7 stabilization or recorder readiness failed")
                if not self.feedback.canonical_valid or not self.feedback.healthy:
                    raise ValueError("feedback not verified")
                if time.monotonic_ns()-self.feedback.stamp > 100_000_000:
                    raise ValueError("stale feedback")
                self.raw.mkdir(parents=True, exist_ok=True)
                # Recorder readiness probe contains no observations or actions.
                probe = self.raw / (".probe-"+secrets.token_hex(8))
                with probe.open("x"):
                    pass
                probe.unlink()
                self.owner = secrets.token_urlsafe(24)
                self.episode = self.raw / secrets.token_hex(12)
                self.session = OfflineIntervention(self.source,self.controller,self.home)
                self.sequence = 0
            elif op in ("done", "key", "finish"):
                if not self.session or message.get("owner") != self.owner:
                    raise ValueError("session ownership required")
                if op == "finish" and (self.session.phase == "finished" or self.key == "stop"):
                    return self.snapshot()
                seq = message.get("sequence")
                if not isinstance(seq,int) or isinstance(seq,bool) or seq != self.sequence+1:
                    raise ValueError("stale command")
                if self.key:
                    raise ValueError("previous command not applied")
                if op == "finish" and not self.snapshot()["can_finish"]:
                    raise ValueError("no effective correction to finish")
                key = {"done":"done","finish":"stop"}.get(op,message.get("key"))
                if key == "4":
                    raise ValueError("4 selects SCRIPT, unavailable for G7-only DAgger")
                if op == "key" and key not in MODE_KEYS:
                    raise ValueError("unsupported G7 mode key")
                if op == "key" and (self.session.pending is not None or self.session.phase not in ("armed","correcting","returning")):
                    raise ValueError("mode transition or session is not ready")
                if op == "key" and self.session.finishing and not self.session.at_home(self.feedback.state[:6]):
                    raise ValueError("policy has not returned to initial position")
                self.key = key
                self.sequence = seq
            else:
                raise ValueError("unknown operation")
            return self.snapshot()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            data = json.loads(self.rfile.readline(8193))
            if data.pop("token",None) != self.server.token:
                raise ValueError("invalid IPC credential")
            response = self.server.runner.request(data)
        except Exception as exc:
            response = {"error":str(exc)}
        self.wfile.write(json.dumps(response).encode()+b"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket",type=Path,required=True)
    parser.add_argument("--raw",type=Path,required=True)
    parser.add_argument("--missing-g7", action="store_true")
    parser.add_argument("--recorder-failure", action="store_true")
    args = parser.parse_args()
    parent = args.socket.parent.stat()
    if parent.st_uid != os.getuid() or parent.st_mode & 0o077:
        parser.error("socket directory must be private (0700)")
    token = secrets.token_urlsafe(32)
    token_path = Path(str(args.socket)+".token")
    with token_path.open("x") as f:
        os.chmod(token_path,0o600)
        f.write(token)
    with socketserver.ThreadingUnixStreamServer(str(args.socket),Handler) as server:
        os.chmod(args.socket,0o600)
        server.token = token
        server.runner = Runner(args.raw, missing_g7=args.missing_g7, recorder_failure=args.recorder_failure)
        try:
            server.serve_forever()
        finally:
            server.runner.done.set()
            server.runner.thread.join()
            server.runner.close_recording()


if __name__ == "__main__":
    main()
