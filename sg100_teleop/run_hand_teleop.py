"""Hand-only AVP/G7 -> existing retargeter -> SG100, without MuJoCo.

Run with ``python -m sg100_teleop.run_hand_teleop --help``.
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
import os
from pathlib import Path
import re
import select
import signal
import stat
import sys
import time
import unicodedata

import numpy as np

from sg100_teleop.calibration.io import load_calibration
from sg100_teleop.control.joint_command_filter import JointCommandFilter
from sg100_teleop.retargeting.sg100_retargeter import DEFAULT_SEMANTICS_PATH
from sg100_teleop.robot.sg100_driver import SG100HardwareMap
from sg100_teleop.robot.sg100_restricted_avp_backend import (
    DEFAULT_HARDWARE_VALIDATED_JOINTS, SG100RestrictedAVPBackend,
)
from sg100_teleop.tracking.avp_adapter import AVPHandAdapter
from sg100_teleop.tracking.hand_source import (
    add_hand_source_arguments, create_hand_retargeter, create_hand_source, same_serial_port,
)


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CALIBRATION = ROOT / "sg100_teleop/config/avp_right_calibration.yaml"


def parse_operator_line(line):
    """Accept explicit command letters, including pasted or full-width input."""
    normalized = unicodedata.normalize("NFKC", line).strip().upper()
    if not normalized:
        return []
    if re.fullmatch(r"[CADEQ\s,、;]+", normalized):
        return [char for char in normalized if char in "CADEQ"]
    return [normalized]


class TerminalCommands:
    """Read the fd directly so TextIOWrapper read-ahead cannot hide commands.

    select(stdin) + stdin.readline() can consume both C and A into Python's
    text buffer on the first read. The fd then looks empty while A remains
    unread. Keep our own buffer and process one command per control cycle.
    """

    def __init__(self, stream):
        self.fd = stream.fileno()
        self.buffer = ""
        self.pending = deque()
        self.eof = False
        self._console = sys.platform == "win32" and stream.isatty()
        self._pipe = sys.platform == "win32" and stat.S_ISFIFO(os.fstat(self.fd).st_mode)

    def _read_console(self):
        import msvcrt

        # Wait for Enter without blocking the control loop or its watchdog.
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key in ("\x00", "\xe0"):
                msvcrt.getwch()  # discard the scan code of a special key
            elif key == "\x1a":  # Ctrl+Z
                self.eof = True
                self.buffer = ""
                break
            elif key in ("\r", "\n"):
                print(flush=True)
                self.pending.extend(parse_operator_line(self.buffer))
                self.buffer = ""
                break
            elif key == "\b" and self.buffer:
                self.buffer = self.buffer[:-1]
                print("\b \b", end="", flush=True)
            elif key.isprintable():
                self.buffer += key
                print(key, end="", flush=True)

    def _readable(self):
        if sys.platform != "win32":
            return bool(select.select([self.fd], [], [], 0)[0])
        if not self._pipe:
            return True  # redirected file
        import _winapi
        import msvcrt

        try:
            available, _ = _winapi.PeekNamedPipe(msvcrt.get_osfhandle(self.fd), 0)
        except BrokenPipeError:
            return True  # read EOF and disarm
        return available > 0

    def poll(self):
        if self.pending:
            return self.pending.popleft()
        if self.eof:
            return ""
        if self._console:
            self._read_console()
        elif self._readable():
            data = os.read(self.fd, 4096)
            if not data:
                self.eof = True
            else:
                self.buffer += data.decode("utf-8", errors="replace").replace("\r", "\n")
            while "\n" in self.buffer:
                line, self.buffer = self.buffer.split("\n", 1)
                self.pending.extend(parse_operator_line(line))
            if self.eof and self.buffer:
                self.pending.extend(parse_operator_line(self.buffer))
                self.buffer = ""
        if self.pending:
            return self.pending.popleft()
        return "" if self.eof else None


def capture_hand_diagnostics(driver):
    """Record error evidence without sending queries or changing robot state."""
    details = {}
    try:
        details["driver_diagnostics"] = driver.diagnostics
    except Exception as exc:
        details["driver_diagnostics_error"] = repr(exc)
    try:
        feedback = getattr(driver, "latest_feedback", None)
        details["latest_feedback"] = feedback
        details["feedback_age_ms"] = (
            (time.monotonic_ns() - feedback.received_monotonic_ns) / 1e6
            if feedback is not None else None
        )
    except Exception as exc:
        details["feedback_diagnostics_error"] = repr(exc)
    return details


def add_direct_arguments(parser):
    parser.add_argument("--no-mujoco", action="store_true",
                        help="Hand-only terminal control; no model, viewer, IK or AVP scene stream")
    parser.add_argument("--hand-backend", choices=("dry-run", "real"), default="dry-run",
                        help="dry-run computes commands without opening the SG100")
    parser.add_argument("--hand-port", help="SG100 palm serial port (required for real)")
    parser.add_argument("--hand-baudrate", type=int, default=1_000_000)
    parser.add_argument("--hand-sdk-dir", type=Path)
    parser.add_argument("--sg100-real-joints", nargs="+", default=DEFAULT_HARDWARE_VALIDATED_JOINTS)
    parser.add_argument("--control-hz", type=float, default=100.0)
    parser.add_argument("--duration", type=float, help="Optional run duration in seconds")
    parser.add_argument("--log-dir", type=Path, help="Real hardware error-log session directory")


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    add_hand_source_arguments(parser)
    add_direct_arguments(parser)
    parser.add_argument("--ip", help="AVP IP, required only for --hand-source avp")
    parser.add_argument("--connection-timeout", type=float, default=30.0)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--semantics", type=Path, default=DEFAULT_SEMANTICS_PATH)
    parser.add_argument("--filter-tau", type=float, default=0.06)
    parser.add_argument("--max-velocity", type=float, default=4.0, help="Command velocity limit, rad/s")
    parser.add_argument("--tracking-timeout", type=float, default=0.1,
                        help="Maximum source-frame age in seconds")
    parser.add_argument("--verbose", action="store_true")
    return parser


def validate_arguments(parser, args):
    if not args.no_mujoco:
        parser.error("Pass --no-mujoco for direct hand control")
    if args.hand_source == "g7" and not args.glove_port:
        parser.error("--hand-source g7 requires --glove-port")
    if args.hand_source == "avp" and not args.ip:
        parser.error("--hand-source avp requires --ip")
    if args.hand_backend == "real" and not args.hand_port:
        parser.error("--hand-backend real requires --hand-port")
    if (args.hand_source == "g7" and args.hand_backend == "real"
            and same_serial_port(args.glove_port, args.hand_port)):
        parser.error("G7 and SG100 must use different serial ports")
    for name in ("control_hz", "connection_timeout", "filter_tau", "max_velocity", "tracking_timeout"):
        value = getattr(args, name)
        if not np.isfinite(value) or value <= 0:
            parser.error(f"--{name.replace('_', '-')} must be finite and > 0")
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and > 0")
    if not 1 <= args.control_hz <= 500:
        parser.error("--control-hz must be between 1 and 500")
    if not args.sg100_real_joints or set(args.sg100_real_joints) - set(DEFAULT_HARDWARE_VALIDATED_JOINTS):
        parser.error("--sg100-real-joints must be in the existing backend allowlist")
    if args.glove_baudrate <= 0 or args.hand_baudrate <= 0:
        parser.error("Serial baudrates must be > 0")


class DirectHandController:
    """The same calibrated feature -> SG100Retargeter -> filter -> backend chain."""

    def __init__(self, adapter, retargeter, command_filter, *, backend=None, timeout_s=0.1):
        self.adapter = adapter
        self.retargeter = retargeter
        self.command_filter = command_filter
        self.backend = backend
        self.timeout_ns = int(timeout_s * 1e9)
        self.last_received_ns = 0
        self.q_goal = None
        self.anchored = False
        self.enabled = False
        self.estopped = False
        self.reason = "WAITING_FOR_TRACKING"

    def fresh(self, now_ns):
        return self.q_goal is not None and 0 <= now_ns - self.last_received_ns <= self.timeout_ns

    def disarm(self, reason):
        self.enabled = False
        self.anchored = False
        self.reason = reason
        if self.backend is not None:
            self.backend.set_enabled(False)

    def ingest(self, sample, now_ns):
        if sample is None:
            return
        age = now_ns - sample.received_monotonic_ns
        if not sample.valid or not 0 <= age <= self.timeout_ns:
            self.q_goal = None
            self.disarm(sample.reason or "STALE_TRACKING")
            return
        try:
            canonical = self.adapter.convert(sample.hand)
            q_goal = np.asarray(self.retargeter.retarget(canonical), dtype=np.float64)
            if q_goal.shape != (11,) or not np.all(np.isfinite(q_goal)):
                raise ValueError("retargeter must return 11 finite joint angles")
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.q_goal = None
            self.disarm(f"INVALID_HAND_GEOMETRY:{exc}")
            return
        recovered = not self.fresh(now_ns)
        self.q_goal = q_goal
        self.last_received_ns = sample.received_monotonic_ns
        if recovered and not self.anchored and not self.enabled and not self.estopped:
            self.reason = "TRACKING_READY_PRESS_C"

    def status(self, now_ns):
        return {
            "state": self.reason,
            "tracking_fresh": self.fresh(now_ns),
            "tracking_age_ms": (
                (now_ns - self.last_received_ns) / 1e6 if self.last_received_ns else None
            ),
            "anchored": self.anchored,
            "enabled": self.enabled,
            "estopped": self.estopped,
        }

    def command(self, command, now_ns):
        command = command.strip().upper()
        if command == "C":
            if self.estopped:
                return "C rejected: ESTOP_LATCHED; restart required"
            if not self.fresh(now_ns):
                return f"C rejected: fresh tracking required (state={self.reason})"
            self.disarm("ANCHORING")
            if self.backend is not None:
                result = self.backend.anchor(self.q_goal)
                if not result.accepted:
                    self.reason = result.reason
                    return result.reason
            self.command_filter.reset(self.q_goal)
            self.anchored = True
            self.reason = "ANCHORED_ZERO_OUTPUT"
        elif command == "A":
            if self.estopped:
                return "A rejected: ESTOP_LATCHED; restart required"
            if not self.anchored or not self.fresh(now_ns):
                return f"A rejected: C anchor and fresh tracking required (state={self.reason}, anchored={self.anchored})"
            if self.backend is not None:
                self.backend.set_enabled(True)
            self.enabled = True
            self.reason = "ENABLED"
        elif command == "D":
            self.disarm("DISARMED")
        elif command == "E":
            self.estopped = True
            self.disarm("EMERGENCY_STOP")
            if self.backend is not None:
                self.backend.emergency_stop()
        else:
            return f"Unrecognized command {command!r}. Commands: C anchor, A enable, D disable, E latched stop, Q quit (then Enter)"
        return self.reason

    def tick(self, now_ns, dt_s):
        if not self.fresh(now_ns):
            if self.anchored or self.enabled:
                self.disarm("STALE_TRACKING")
            return None
        if not self.enabled:
            return None
        if not 0 < dt_s <= self.timeout_ns * 1e-9:
            self.disarm("CONTROL_LOOP_STALL")
            return None
        qcmd = self.command_filter.update(self.q_goal, dt_s)
        if self.backend is not None:
            result = self.backend.submit(
                qcmd, tracking_received_ns=self.last_received_ns, now_ns=now_ns, dt_s=dt_s,
            )
            if not result.accepted:
                self.disarm(result.reason)
        return qcmd


def run_direct(args):
    # Load and validate all software configuration before touching hardware.
    adapter = AVPHandAdapter(load_calibration(args.calibration))
    retargeter = create_hand_retargeter(args)
    hardware_map = SG100HardwareMap()
    if tuple(retargeter.joint_order) != tuple(hardware_map.software_joint_order):
        raise ValueError("Retargeter joint order does not match the SG100 hardware map")
    command_filter = JointCommandFilter(11, tau=args.filter_tau, max_velocity=args.max_velocity)
    source = create_hand_source(args)
    driver = backend = recorder = None
    outcome = "stopped"
    controller = None
    def stop_on_signal(*_):
        raise KeyboardInterrupt

    old_sigterm = signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        if args.hand_backend == "real":
            from sg100_teleop.robot.sg100_sdk_driver import SG100SDKDriver
            from sg100_teleop.recording.real_hardware_error_recorder import RealHardwareErrorRecorder
            session_dir = args.log_dir or ROOT / "recording" / ("hand_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
            recorder = RealHardwareErrorRecorder(session_dir, context={
                "hand_source": args.hand_source,
                "hand_port": args.hand_port,
                "sg100_real_joints": args.sg100_real_joints,
                "control_hz": args.control_hz,
                "tracking_timeout_s": args.tracking_timeout,
                "retarget_reverse_base_joints": sorted(retargeter.reverse_base_joints),
                "retarget_fixed_joint_targets_rad": retargeter.fixed_joint_targets,
            })
            print(f"Hardware error log: {recorder.path}")
            driver = SG100SDKDriver(args.hand_port, baudrate=args.hand_baudrate,
                                    sdk_dir=args.hand_sdk_dir, hardware_map=hardware_map)
            backend = SG100RestrictedAVPBackend(
                driver, joint_allowlist=args.sg100_real_joints,
                stale_tracking_s=args.tracking_timeout,
                max_velocity_rad_s=args.max_velocity,
                max_cycle_delta_rad=0.20, tracking_spike_rad=1.00,
            )
        controller = DirectHandController(adapter, retargeter, command_filter,
                                          backend=backend, timeout_s=args.tracking_timeout)
        source.start()
        if driver is not None:
            driver.connect()
            driver.start()
            driver.enter_realtime()
        print(f"Hand input: {args.hand_source}; backend: {args.hand_backend}; MuJoCo: disabled")
        print(f"Retargeting: {Path(args.semantics).resolve()}")
        if retargeter.fixed_joint_targets:
            print(f"Fixed retarget targets (rad): {retargeter.fixed_joint_targets}")
        print(f"Calibration: {Path(args.calibration).resolve()}")
        print("C anchor -> A enable; D disable; E latched stop; Q quit. Press Enter after each command.")
        # A 100 Hz loop can run twice in one GetTickCount64 tick on
        # Windows. Use the high-resolution clock for elapsed time only.
        start = previous = time.perf_counter()
        last_print = -float("inf")
        previous_reason = controller.reason
        commands = TerminalCommands(sys.stdin)
        while args.duration is None or time.perf_counter() - start < args.duration:
            loop_start = time.perf_counter()
            dt_s = loop_start - previous
            previous = loop_start
            controller.ingest(source.poll(), time.monotonic_ns())
            line = commands.poll()
            if line is not None:
                if line == "":
                    # Losing the operator channel must not leave active output.
                    controller.disarm("OPERATOR_INPUT_CLOSED")
                    break
                if line.strip().upper() == "Q":
                    break
                message = controller.command(line, time.monotonic_ns())
                status = controller.status(time.monotonic_ns())
                print(f"Command {line!r}: {message}; anchored={status['anchored']}, enabled={status['enabled']}")
                if recorder is not None:
                    recorder.record(
                        severity="INFO" if message in ("ANCHORED_ZERO_OUTPUT", "ENABLED", "DISARMED") else "WARNING",
                        component="operator", event="OPERATOR_COMMAND", message=message,
                        details={"command": line, **status},
                    )
            qcmd = controller.tick(time.monotonic_ns(), dt_s)
            if controller.reason != previous_reason:
                print(f"Hand state: {controller.reason}")
                if recorder is not None:
                    details = controller.status(time.monotonic_ns())
                    if backend is not None and controller.reason == backend.last_stop_reason:
                        details.update(capture_hand_diagnostics(driver))
                        details["q_goal_canonical_rad"] = controller.q_goal
                        details["q_filtered_canonical_rad"] = command_filter.value
                        details["last_sent_sdk_target_deg"] = backend._last_sdk_target
                        last_error = details.get("driver_diagnostics", {}).get("last_sdk_error")
                        if last_error is not None:
                            print(f"SG100 SDK error: source={last_error['source_address_hex']} "
                                  f"result={last_error['result']} ({last_error['result_name']})")
                    recorder.record(severity="INFO" if controller.reason in ("ENABLED", "ANCHORED_ZERO_OUTPUT", "DISARMED", "TRACKING_READY_PRESS_C") else "WARNING",
                                    component="hand_control", event=controller.reason, message=controller.reason,
                                    details=details)
                previous_reason = controller.reason
            if backend is not None:
                for event in backend.drain_safety_events():
                    print(f"SG100: {event.event} ({event.joint_name})")
                    recorder.record(severity="WARNING", component="sg100_real_hand",
                                    event=event.event, message=event.event, details=vars(event))
            if args.verbose and loop_start - last_print >= 0.5:
                print("control:", controller.status(time.monotonic_ns()))
                print("q_goal(rad):", None if controller.q_goal is None else np.round(controller.q_goal, 3),
                      "q_cmd(rad):", None if qcmd is None else np.round(qcmd, 3))
                last_print = loop_start
            time.sleep(max(0.0, 1.0 / args.control_hz - (time.perf_counter() - loop_start)))
    except KeyboardInterrupt:
        pass
    except BaseException as exc:
        outcome = "error"
        if recorder is not None:
            recorder.record_exception(component="hand_control", event="UNHANDLED_EXCEPTION", exception=exc,
                                      details=capture_hand_diagnostics(driver) if driver is not None else None)
        raise
    finally:
        # Attempt every cleanup, even if a failed transport rejects passive hold.
        actions = []
        if driver is not None:
            actions.extend((driver.stop, driver.disconnect))
        actions.append(source.close)
        for action in actions:
            try:
                action()
            except Exception as exc:
                print(f"Cleanup failed: {exc}", file=sys.stderr)
                outcome = "error"
                if recorder is not None:
                    recorder.record_exception(component="cleanup", event="CLEANUP_FAILED", exception=exc)
        if recorder is not None:
            recorder.finish(outcome=outcome)
        signal.signal(signal.SIGTERM, old_sigterm)
    return 1 if outcome == "error" else 0


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    validate_arguments(parser, args)
    return run_direct(args)


if __name__ == "__main__":
    raise SystemExit(main())
