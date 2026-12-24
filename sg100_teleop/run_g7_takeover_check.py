"""Glove + SG100 only: Mode 5 takeover rehearsal on the real hand. A test tool.

It is not an entry of the DAgger pipeline: the web console and the pi0.5 runner
cannot reach it, and the arm, cameras and policy are absent (the arm is a fixed
home pose). It exists to check, on hardware, that the existing chain

    G7 -> features -> calibration -> closure -> GraspModeController
        -> JointCommandFilter -> SG100RestrictedAVPBackend -> SG100

teleops the mode the way a recording says it should, through the real
OfflineIntervention takeover, and to log every tick next to what the hand
reports back.

Real hardware needs its explicit port arguments plus ``--hand-backend real``;
the default opens nothing. ``--replay`` feeds a vendor replay.csv through the
same chain on a simulated hand, so the tool itself can be checked offline.

    C anchor at the retargeted hand, A enable, P converge onto the mode posture,
    T take over (nothing moves at that instant), then 1/2/3/5/6, done, stop,
    D disable, E stop, Q quit. Press Enter after each command.

Run with ``python -m sg100_teleop.run_g7_takeover_check --help``.
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import select
import signal
import sys
import time
from types import SimpleNamespace

import numpy as np

from sg100_teleop.calibration.io import load_calibration
from sg100_teleop.control import g7_intervention
from sg100_teleop.control.g7_intervention import MODE_KEYS, Feedback, OfflineIntervention
from sg100_teleop.control.grasp_mode import (
    CLAW_GRIPPER_TRAVEL_RAD,
    PINCH_J2_TRAVEL_RAD,
    GraspMode,
    GraspModeController,
)
from sg100_teleop.control.joint_command_filter import JointCommandFilter
from sg100_teleop.retargeting.sg100_retargeter import DEFAULT_SEMANTICS_PATH, SG100Retargeter
from sg100_teleop.robot.sg100_driver import HAND_DOF, MODE_JOINT_POSITION, SG100HardwareMap
from sg100_teleop.robot.sg100_restricted_avp_backend import (
    DEFAULT_HARDWARE_VALIDATED_JOINTS,
    SG100RestrictedAVPBackend,
)
from sg100_teleop.run_hand_teleop import DEFAULT_CALIBRATION, DirectHandController
from sg100_teleop.tracking.avp_adapter import AVPHandAdapter
from sg100_teleop.tracking.g7_pinch_closure import ApertureClosureController, G7PinchClosure
from sg100_teleop.tracking.g7_source import G7HandSource, g7_joints_to_hand
from sg100_teleop.tracking.hand_source import HandInputSample

ROOT = Path(__file__).resolve().parents[1]
MODES = {"1": GraspMode.FREE, "2": GraspMode.HAND, "3": GraspMode.CLAW, "5": GraspMode.PINCH}
HOME_ARM = np.zeros(6)  # no arm is connected: feedback and the policy command stay home
CONTROL_HZ = 30.0  # the production loop rate; the takeover session assumes it
LANDED_RAD = 1e-3
HELP = ("Commands: C anchor, A enable, P mode posture, T take over (with an open hand), 1/2/3/5/6 modes, "
        "done, stop, D disable, E latched stop, M aperture, Q quit. Press Enter after each command.")


def load_replay(path: Path):
    """The 21 joint positions (metres) and the glove rate of a vendor replay.csv."""
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle)
        names = [name.strip() for name in next(reader)]
        try:
            columns = [names.index(f"joint{k}_{axis}_m") for k in range(21) for axis in "xyz"]
            stamp = names.index("relative_us")
        except ValueError as exc:
            raise ValueError(f"{path} is not a vendor replay.csv: {exc}") from None
        rows = np.asarray([[_number(row[column]) for column in (*columns, stamp)] for row in reader if row])
    # A frame without a solved pose has blank cells; it is skipped, as the live source would mark it invalid.
    rows = rows[np.isfinite(rows).all(axis=1)]
    if len(rows) < 30:
        raise ValueError("replay.csv needs at least 30 frames with finite joint positions")
    rate = 1e6 / float(np.median(np.diff(rows[:, -1])))
    if not 50.0 <= rate <= 500.0:
        raise ValueError(f"replay.csv glove rate {rate:.1f} Hz is not plausible")
    return rows[:, :63].reshape(len(rows), 21, 3), rate


def _number(cell: str) -> float:
    return float(cell) if cell.strip() else float("nan")


class ReplayG7Source(G7HandSource):
    """A replay.csv read back at its own rate, with the live source's poll semantics."""

    def __init__(self, path: Path, speed: float = 1.0):
        self.position, self.rate_hz = load_replay(path)
        self.speed = float(speed)
        self._start = self._seen = None
        self.frame = 0

    def start(self):
        self._start = time.monotonic_ns()

    def poll(self):
        if self._start is None:
            return None
        now = time.monotonic_ns()
        elapsed = (now - self._start) * 1e-9 * self.speed
        self.frame = min(len(self.position) - 1, int(elapsed * self.rate_hz))
        sequence = (1, self.frame)
        if sequence == self._seen:
            return None  # the same frame as last tick, as the live source reports it
        self._seen = sequence
        # Stamped at the frame's own time, like a decoded live frame: never later than the tick.
        return HandInputSample(g7_joints_to_hand(self.position[self.frame]), sequence,
                               self._start + int(round(self.frame / self.rate_hz * 1e9 / self.speed)))

    def close(self):
        pass


class SimulatedSG100:
    """An ideal mode-7 SG100 for ``--hand-backend dry-run``: it reports back what it was sent."""

    def __init__(self, vendor_ranges):
        self.vendor_user_ranges = vendor_ranges
        self.fault_active, self.serial_open = False, True
        self.diagnostics = {"crc_error_count": 0}
        self._positions = np.zeros(HAND_DOF)

    def send_mode7_zero_output_sdk_targets(self, positions):
        self._positions = np.asarray(positions, dtype=np.float64).copy()
        return SimpleNamespace(sent_monotonic_ns=time.monotonic_ns())

    def send_mode7_active_allowlist(self, indices, positions):
        self._positions = np.asarray(positions, dtype=np.float64).copy()
        return SimpleNamespace(sent_monotonic_ns=time.monotonic_ns())

    def hold_passive(self):
        return True

    def read_feedback(self):
        return SimpleNamespace(
            valid=True, received_monotonic_ns=time.monotonic_ns(),
            joint_modes=(MODE_JOINT_POSITION,) * HAND_DOF,
            sdk_callback_positions_rad=np.deg2rad(self._positions),
        )


class HandDevice:
    """The production SG100 command envelope over a real or simulated driver."""

    def __init__(self, driver, args):
        self.backend = SG100RestrictedAVPBackend(
            driver, joint_allowlist=args.sg100_real_joints,
            stale_tracking_s=args.tracking_timeout,
            max_velocity_rad_s=args.max_velocity,
            max_cycle_delta_rad=0.20, tracking_spike_rad=1.00,
        )
        self.driver = driver
        self.effective = np.zeros(HAND_DOF)  # canonical, what the envelope last sent
        self.target_deg = np.zeros(HAND_DOF)  # SDK user degrees
        self.rejections = 0
        self.reason = ""

    def anchor(self, canonical):
        return self._take(self.backend.anchor(canonical))

    def set_enabled(self, enabled):
        self.backend.set_enabled(enabled)

    def submit(self, canonical, tracking_ns, now_ns, dt_s):
        return self._take(self.backend.submit(
            canonical, tracking_received_ns=tracking_ns, now_ns=now_ns, dt_s=dt_s))

    def _take(self, result):
        if result.accepted:
            self.effective = result.effective_canonical_qcmd_rad.copy()
            if result.sdk_target_deg is not None:
                self.target_deg = result.sdk_target_deg.copy()
            self.reason = ""
        else:
            self.rejections += 1
            self.reason = result.reason
        return result

    def reported_sdk_deg(self):
        """What the hand reports, in SDK degrees; not canonical until F_fb is validated."""
        feedback = self.driver.read_feedback()
        if feedback is None or not feedback.valid:
            return None
        return np.degrees(feedback.sdk_callback_positions_rad)


class Rehearsal:
    def __init__(self, args, log):
        self.args = args
        self.mode = GraspMode(MODES[args.mode])
        hardware_map = SG100HardwareMap()
        adapter = AVPHandAdapter(load_calibration(args.calibration))
        retargeter = SG100Retargeter(args.semantics)
        if tuple(retargeter.joint_order) != tuple(hardware_map.software_joint_order):
            raise ValueError("Retargeter joint order does not match the SG100 hardware map")
        command_filter = JointCommandFilter(11, tau=args.filter_tau, max_velocity=args.max_velocity)
        if args.closure == "aperture":
            closure = G7PinchClosure(neutral_m=args.aperture_neutral_mm / 1000.0,
                                     active_m=args.aperture_active_mm / 1000.0)
            controller = ApertureClosureController(adapter, retargeter, command_filter, closure=closure,
                                                   timeout_s=args.tracking_timeout)
        else:
            controller = DirectHandController(adapter, retargeter, command_filter,
                                              timeout_s=args.tracking_timeout)
        self.controller = controller
        self.source = (ReplayG7Source(args.replay, args.replay_speed) if args.replay else G7HandSource(
            args.glove_sdk_dir, args.glove_port, baud=args.glove_baudrate,
            profile_path=args.glove_profile, cache_dir=args.glove_cache_dir,
            max_frame_age_s=args.tracking_timeout, connection_timeout=args.connection_timeout))
        # Built off the control tick: each controller parses the hardware map YAML.
        self.shape = GraspModeController(initial_mode=self.mode)
        self.index = self.shape.index_of
        self.index_j2 = self.index["index_j2"]
        self.travel = PINCH_J2_TRAVEL_RAD if self.mode == GraspMode.PINCH else CLAW_GRIPPER_TRAVEL_RAD
        self.prepare_filter = JointCommandFilter(11)
        self.preparing = False
        self.prepared = False  # the hand is on the mode posture a takeover expects
        self.enabled = False
        self.session = self.last_session = None
        self.feedback = self.policy = None
        self.device = None
        self.log = log.open("x", newline="")
        self.writer = csv.writer(self.log)
        joints = hardware_map.software_joint_order
        self.writer.writerow(
            ["monotonic_ns", "phase", "key", "closure", "index_j2_deg", "thumb_j2_deg", "accepted", "reason",
             "reported_valid", "frame", "glove_age_ms", "aperture_mm", *[f"effective_{name}" for name in joints],
             *[f"target_{name}_deg" for name in joints], *[f"reported_{name}_deg" for name in joints],
             *[f"error_{name}_deg" for name in joints]])
        self.rows = 0
        self.max_error_deg = np.zeros(HAND_DOF)
        self.sum_error_deg = np.zeros(HAND_DOF)
        self.error_samples = 0

    def tick(self, now, dt_s, key=""):
        closure = float("nan")
        self.glove_age_ns = None
        if self.session is not None:  # the session polls the glove and ingests the controller itself
            phase = self.session.phase
            if phase == "finished":
                # The closed session keeps the hand on its last posture; D releases it.
                self._write(now, phase, key, closure, None)
                return
            self.feedback.stamp = now
            self.feedback.healthy = not getattr(self.device.driver, "fault_active", False)
            output = self.session.tick(now, self.policy, self.feedback, key)
            self.glove_age_ns = now - self.controller.last_received_ns
            result = self.device.submit(output[6:], self.controller.last_received_ns, now, dt_s)
            if not result.accepted:
                raise RuntimeError(f"SG100 rejected the takeover command: {result.reason}")
            self.feedback.effective_hand = self.device.effective.copy()
            self.feedback.state[6:] = self.feedback.effective_hand
            # The hand is in the mode its controller shapes, as the web simulator reports it;
            # the session confirms the switch once the commanded posture has landed.
            self.feedback.mode = self.mode = self.session.shape.mode
            closure = self.session.conditioner.last_output
        else:
            sample = self.source.poll()
            # As the session does: a frame decoded after the tick's time is newer, not stale.
            sample_now = max(now, sample.received_monotonic_ns) if sample is not None else now
            self.controller.ingest(sample, sample_now)
            self.glove_age_ns = None if sample is None else now - sample.received_monotonic_ns
            phase = "preparing" if self.preparing else "manual"
            result = None
            if self.preparing and self.controller.fresh(sample_now):
                closure = self.controller.index_flexion
                # Relative anchor, as at a takeover: the current closure holds the current index_j2.
                offset = self.device.effective[self.index_j2] / self.travel - closure
                desired = self.shape.apply(self.device.effective, dt_s=dt_s, pinch_closure=closure + offset)
                target = self.prepare_filter.update(desired, dt_s)
                result = self.device.submit(target, self.controller.last_received_ns, now, dt_s)
                if (result.accepted and np.allclose(self.device.effective, desired, atol=LANDED_RAD, rtol=0)
                        and np.allclose(target, desired, atol=LANDED_RAD, rtol=0)):
                    self.preparing, self.prepared = False, True
                    print(f"[HAND] mode posture reached: {self.mode.value} (glove closure {closure:.2f})")
        self._write(now, phase, key, closure, result)

    def _write(self, now, phase, key, closure, result):
        effective = self.device.effective
        # Only the aperture route has it, and only a tick that used a new frame has a fresh one.
        aperture_m = getattr(self.controller, "last_aperture_m", None) if self.glove_age_ns is not None else None
        reported = self.device.reported_sdk_deg()
        error = None if reported is None else reported - self.device.target_deg
        blank = [""] * HAND_DOF
        self.writer.writerow([
            now, phase, key, "" if np.isnan(closure) else round(closure, 5),
            round(float(np.degrees(effective[self.index_j2])), 4),
            round(float(np.degrees(effective[self.index["thumb_j2"]])), 4),
            int(result is not None and result.accepted), self.device.reason if result is not None else "",
            int(reported is not None), getattr(self.source, "frame", ""),
            "" if self.glove_age_ns is None else round(self.glove_age_ns / 1e6, 3),
            "" if aperture_m is None else round(aperture_m * 1000, 2),
            *[round(float(value), 6) for value in effective],
            *[round(float(value), 4) for value in self.device.target_deg],
            *(blank if reported is None else [round(float(value), 4) for value in reported]),
            *(blank if error is None else [round(float(value), 4) for value in error]),
        ])
        self.rows += 1
        # Summaries only over ticks that sent an accepted command: a hand nobody drives reports raw
        # counters that say nothing about the last command.
        if error is not None and result is not None and result.accepted:
            self.max_error_deg = np.maximum(self.max_error_deg, np.abs(error))
            self.sum_error_deg += error  # signed: the mean is the per-joint bias
            self.error_samples += 1
        if self.rows % 300 == 0:
            self.log.flush()

    def command(self, line, now):
        """One operator line: a status message, ("key", k) for the session, or "quit"."""
        text = line.strip().lower()
        device, backend = self.device, self.device.backend
        if text == "q":
            return "quit"
        if text == "m":
            # Per-person calibration: read the open-hand and pads-touching apertures off the live glove.
            aperture = getattr(self.controller, "last_aperture_m", None)
            if aperture is None:
                return "M: no aperture yet (C anchors first; needs --closure aperture)"
            return (f"APERTURE_MM {aperture * 1000:.2f} "
                    f"(neutral {self.args.aperture_neutral_mm} / active {self.args.aperture_active_mm})")
        if text == "e":
            backend.emergency_stop()
            self.session, self.enabled, self.preparing, self.prepared = None, False, False, False
            return "EMERGENCY_STOP (restart to run again)"
        if text == "d":
            if self.enabled:
                device.set_enabled(False)
            self.session, self.enabled, self.preparing, self.prepared = None, False, False, False
            return "DISARMED"
        if text == "c":
            if self.enabled:
                return "C rejected: disable first"
            if backend.estopped:
                return "C rejected: E stop requires restart"
            self.prepared = False
            if self.controller.q_goal is None:
                return "C rejected: fresh tracking required"
            result = device.anchor(self.controller.q_goal)
            return "ANCHORED_ZERO_OUTPUT" if result.accepted else result.reason
        if text == "a":
            if not backend.anchored or backend.estopped:
                return "A rejected: C anchor required; E stop requires restart"
            device.set_enabled(True)
            self.enabled = True
            return "ENABLED"
        if text == "p":
            if not self.enabled or self.session is not None:
                return "P rejected: enable first; not during a takeover"
            self.prepare_filter.reset(device.effective)
            self.preparing = True
            return f"CONVERGING_ON_{self.mode.value.upper()}"
        if text == "t":
            if not self.enabled or self.preparing or self.session is not None or not self.prepared:
                return "T rejected: enable and reach the mode posture first (P)"
            # Say how far the preset can close from here. With a relative anchor the takeover closure
            # holds the present index_j2, so a partly closed hand costs travel; two-sided keeps both ends.
            closure = float(self.controller.index_flexion or 0.0)
            full = np.degrees(self.travel)
            hint = ""
            if g7_intervention.TAKEOVER_ANCHORING == "relative":
                held = float(device.effective[self.index_j2]) / self.travel
                reach = np.degrees(self.travel * min(1.0, 1.0 + held - closure))
                if reach < full - 0.5:
                    hint = (f"; index_j2 can close to {reach:.1f} deg from here, "
                            f"take over with an open hand for {full:.1f} deg")
            # The absent policy left the hand where it is; the session inherits that posture.
            self.last_session = self.session = OfflineIntervention(self.source, self.controller, HOME_ARM)
            self.prepared = False  # a takeover, or its end, leaves the hand somewhere else
            self.policy = np.concatenate((HOME_ARM, device.effective))
            self.feedback = Feedback(now, np.concatenate((HOME_ARM, device.effective)),
                                     device.effective.copy(), self.mode, True, True)
            return f"TAKEOVER_REQUESTED (glove closure {closure:.2f}{hint})"
        if text == "4":
            # The session faults on 4 (SCRIPT is no G7 morphology); say so instead of ending a takeover.
            return "4 selects SCRIPT and is not available for G7; nothing was sent"
        if self.session is not None and text in (*MODE_KEYS, "done", "stop"):
            return ("key", text)
        return HELP

    def summary(self, outcome):
        session = self.last_session
        joints = list(self.index)
        return dict(
            tool="g7_takeover_check", purpose="test only; not a DAgger pipeline entry",
            simulated_hand=self.args.hand_backend == "dry-run",
            glove="replay: " + str(self.args.replay) if self.args.replay else "live G7",
            hand_port=self.args.hand_port if self.args.hand_backend == "real" else None,
            mode=self.mode.value, closure=self.args.closure,
            aperture_mm=[self.args.aperture_neutral_mm, self.args.aperture_active_mm]
            if self.args.closure == "aperture" else None,
            ticks=self.rows, outcome=outcome,
            rejections=self.device.rejections, last_rejection=self.device.reason,
            takeover=dict(session.takeover) if session is not None else None,
            session_phase=session.phase if session is not None else None,
            session_rows=len(session.rows) if session is not None else 0,
            supervised_rows=sum(bool(row["supervised"]) for row in session.rows) if session is not None else 0,
            mode_events=[event["key"] for event in session.events] if session is not None else [],
            reported_error_deg=dict(
                samples=self.error_samples,
                max=dict(zip(joints, np.round(self.max_error_deg, 3).tolist())),
                mean=dict(zip(joints, np.round(self.sum_error_deg / max(1, self.error_samples), 3).tolist())),
            ),
            hand_crc_errors=getattr(self.device.driver, "diagnostics", {}).get("crc_error_count"),
            note=("reported error = SDK callback minus sent target per joint, over ticks that sent an accepted "
                  "command; SDK-user degrees, not canonical until F_fb is validated"),
        )


def add_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--hand-backend", choices=("dry-run", "real"), default="dry-run",
                        help="dry-run drives a simulated hand and opens nothing (default)")
    parser.add_argument("--hand-port", help="SG100 palm serial port (required for real)")
    parser.add_argument("--hand-baudrate", type=int, default=1_000_000)
    parser.add_argument("--hand-sdk-dir", type=Path, help="SG100 SDK directory (default: the repo default)")
    parser.add_argument("--glove-port", help="G7 serial port, separate from --hand-port")
    # The same default as the manual G7 teleop: $G7_SDK_DIR, else the home directory of the SDK.
    parser.add_argument("--glove-sdk-dir", type=Path,
                        default=Path(os.environ.get("G7_SDK_DIR", str(Path.home() / "G7_sdk_1.2.8.7_linux_x86_64"))),
                        help="G7 SDK directory (default: $G7_SDK_DIR or ~/G7_sdk_1.2.8.7_linux_x86_64)")
    parser.add_argument("--glove-baudrate", type=int, default=921600)
    parser.add_argument("--glove-profile", type=Path, help="G7 SDK personal hand profile")
    parser.add_argument("--glove-cache-dir", type=Path, help="G7 SDK parameter cache directory")
    parser.add_argument("--replay", type=Path,
                        help="vendor replay.csv read back through the same chain instead of a live glove")
    parser.add_argument("--replay-speed", type=float, default=1.0)
    parser.add_argument("--mode", choices=sorted(MODES), default="5")
    parser.add_argument("--closure", choices=("avp", "aperture"), default="avp",
                        help="avp: calibrated index MCP bend (the existing layer); "
                             "aperture: thumb tip - index tip distance")
    parser.add_argument("--aperture-neutral-mm", type=float)
    parser.add_argument("--aperture-active-mm", type=float)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--semantics", type=Path, default=DEFAULT_SEMANTICS_PATH)
    parser.add_argument("--filter-tau", type=float, default=0.06)
    parser.add_argument("--max-velocity", type=float, default=4.0, help="Command velocity limit, rad/s")
    parser.add_argument("--tracking-timeout", type=float, default=0.1,
                        help="Maximum glove frame age in seconds")
    parser.add_argument("--connection-timeout", type=float, default=30.0)
    parser.add_argument("--duration", type=float, help="Optional run duration in seconds")
    parser.add_argument("--sg100-real-joints", nargs="+", default=DEFAULT_HARDWARE_VALIDATED_JOINTS)
    parser.add_argument("--log-dir", type=Path, help="Default: recording/g7_takeover_check_<timestamp>")
    parser.add_argument("--station-lock", action="store_true",
                        help="Take the station motion interlock for this run (the station owner's explicit "
                             "choice: another sender, a reboot and a released hand are then checked before motion)")
    parser.add_argument("--no-station-lock", action="store_true",
                        help="Accepted and ignored: the motion interlock is off by default; keep older start "
                             "commands working")


def validate_arguments(parser, args) -> None:
    # Real hardware is chosen by naming it: its port, the real backend, nothing implied by a sim flag.
    if args.hand_backend == "real":
        if not args.hand_port:
            parser.error("--hand-backend real requires --hand-port")
        # Read-only look before anything is opened or logged; the lease itself is taken by the driver.
        from sg100_teleop.control.station_authority import STATION

        if args.station_lock and not (STATION / "lock").exists():
            parser.error(f"{STATION / 'lock'} is missing: this machine is not provisioned as a motion station "
                         "(the station administrator provisions it; see the repository README.md, "
                         "工位运动锁（同机运动仲裁）)")
    if not args.replay and not args.glove_port:
        parser.error("pass --glove-port for a live glove or --replay for a recording")
    if args.replay and args.glove_port:
        parser.error("--replay and --glove-port are alternatives")
    if (args.hand_backend == "real" and args.glove_port
            and Path(args.glove_port).resolve() == Path(args.hand_port).resolve()):
        parser.error("G7 and SG100 must use different serial ports")
    for name in ("connection_timeout", "filter_tau", "max_velocity", "tracking_timeout", "replay_speed"):
        value = getattr(args, name)
        if not np.isfinite(value) or value <= 0:
            parser.error(f"--{name.replace('_', '-')} must be finite and > 0")
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and > 0")
    if args.log_dir is not None and args.log_dir.exists():
        # One directory per run: nothing is ever overwritten or appended to.
        parser.error(f"--log-dir {args.log_dir} already exists; pass a new directory for this run")
    if not args.sg100_real_joints or set(args.sg100_real_joints) - set(DEFAULT_HARDWARE_VALIDATED_JOINTS):
        parser.error("--sg100-real-joints must be in the existing backend allowlist")
    if args.closure == "aperture" and (args.aperture_neutral_mm is None or args.aperture_active_mm is None):
        parser.error("--closure aperture needs both --aperture-neutral-mm and --aperture-active-mm")
    if args.aperture_neutral_mm is not None and not (
            np.isfinite([args.aperture_neutral_mm, args.aperture_active_mm]).all()
            and 0.0 <= args.aperture_active_mm < args.aperture_neutral_mm):
        parser.error("aperture calibration needs 0 <= active < neutral, in millimetres")


def build_driver(args):
    from sg100_teleop.robot.sg100_sdk_driver import DEFAULT_SDK_DIR

    if args.hand_backend == "dry-run":
        from sg100_teleop.robot.sg100_sdk_driver import load_vendor_user_ranges

        sdk_dir = args.hand_sdk_dir.expanduser().resolve() if args.hand_sdk_dir else DEFAULT_SDK_DIR
        ranges = load_vendor_user_ranges(sdk_dir)
        if ranges is None:
            raise ValueError(f"no SG100 vendor ranges under {sdk_dir}; pass --hand-sdk-dir")
        return SimulatedSG100(ranges)
    from sg100_teleop.robot.sg100_sdk_driver import SG100SDKDriver

    # The same construction as run_hand_teleop: the driver gets the outbound hardware map.
    return SG100SDKDriver(args.hand_port, baudrate=args.hand_baudrate, sdk_dir=args.hand_sdk_dir,
                          hardware_map=SG100HardwareMap())


def run(args) -> int:
    log_dir = args.log_dir or ROOT / "recording" / ("g7_takeover_check_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    log_dir.mkdir(parents=True, exist_ok=False)
    rehearsal = Rehearsal(args, log_dir / "ticks.csv")
    driver = build_driver(args)
    rehearsal.device = HandDevice(driver, args)
    period = 1.0 / CONTROL_HZ
    outcome = "stopped"

    def stop_on_signal(*_):
        raise KeyboardInterrupt

    old_sigterm = signal.signal(signal.SIGTERM, stop_on_signal)
    print(f"Glove: {'replay ' + str(args.replay) if args.replay else 'live G7'}; hand: {args.hand_backend}; "
          f"mode {rehearsal.mode.value}; closure {args.closure}; arm, cameras and policy: absent")
    print(f"Log: {log_dir}")
    print(HELP)
    try:
        rehearsal.source.start()
        if args.hand_backend == "real":
            from sg100_teleop.control import station_authority

            if args.station_lock:
                station_authority.require_motion("avp")
            else:
                # The motion interlock is off by default; --station-lock is the owner's explicit choice.
                station_authority.waive_station_lock()
                print("[STATION] motion interlock off (default): nothing checks for another sender, a "
                      "reboot or a released hand in this run; pass --station-lock to require it")
            driver.connect()
            driver.start()
            driver.enter_realtime()
        start = previous = time.monotonic()
        stdin_open = True
        key = ""
        while args.duration is None or time.monotonic() - start < args.duration:
            loop_start = time.monotonic()
            dt_s = max(loop_start - previous, 1e-4)
            previous = loop_start
            if stdin_open and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:
                    # Losing the operator channel must not leave active output.
                    stdin_open = False
                    rehearsal.command("d", time.monotonic_ns())
                    break
                reply = rehearsal.command(line, time.monotonic_ns())
                if reply == "quit":
                    break
                if isinstance(reply, tuple):
                    key = reply[1]
                else:
                    print(reply)
            # Taken after the operator line: the session refuses a frame stamped after its tick.
            now = time.monotonic_ns()
            try:
                rehearsal.tick(now, dt_s, key)
            except Exception as exc:  # noqa: BLE001 - the operator reads the reason; the hand holds
                print(f"[TAKEOVER] stopped: {type(exc).__name__}: {exc}")
                outcome = "takeover_stopped"
                rehearsal.session = None
            key = ""
            if rehearsal.session is not None and rehearsal.session.phase == "finished" and outcome != "finished":
                outcome = "finished"
                print("[TAKEOVER] finished: the hand holds its last posture; D releases it")
            for event in rehearsal.device.backend.drain_safety_events():
                print(f"SG100: {event.event} ({event.joint_name})")
            time.sleep(max(0.0, period - (time.monotonic() - loop_start)))
    except KeyboardInterrupt:
        pass
    except BaseException:
        outcome = "error"
        raise
    finally:
        actions = [driver.stop, driver.disconnect] if args.hand_backend == "real" else []
        actions.append(rehearsal.source.close)
        for action in actions:
            try:
                action()
            except Exception as exc:  # noqa: BLE001
                print(f"Cleanup failed: {exc}", file=sys.stderr)
                outcome = "error"
        rehearsal.log.flush()
        rehearsal.log.close()
        (log_dir / "summary.json").write_text(json.dumps(rehearsal.summary(outcome), indent=2) + "\n")
        signal.signal(signal.SIGTERM, old_sigterm)
    return 1 if outcome == "error" else 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_arguments(parser)
    args = parser.parse_args(argv)
    validate_arguments(parser, args)
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
