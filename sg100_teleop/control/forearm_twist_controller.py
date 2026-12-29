"""Incremental RM65 J6 control from world-frame AVP forearm samples."""

from __future__ import annotations

from collections import deque
import math
from statistics import median

import numpy as np
from scipy.spatial.transform import Rotation

from sg100_teleop.tracking.avp_wrist_mapper import rotation_from_two_unit_vectors


# Initial thresholds for offline validation. All angles in the controller are radians.
MAX_GAP_NS = 100_000_000
START_ANGLE = math.radians(2)
START_SPEED = math.radians(10)
STOP_SPEED = math.radians(4)
SLOW_SPEED = math.radians(2)
START_S = 0.050
SLOW_START_S = 0.250
STOP_S = 0.100
MAX_TWIST_SPEED = math.radians(360)
MAX_STEP = math.radians(10)
MAX_SWING = math.radians(30)


def checked_rotation(matrix: np.ndarray) -> np.ndarray:
    """Remove only small roundoff from composed float32 transforms."""
    r = np.asarray(matrix, dtype=np.float64)
    if (r.shape != (3, 3) or not np.isfinite(r).all()
            or np.max(np.abs(r.T @ r - np.eye(3))) > 1e-5
            or np.linalg.det(r) <= 0):
        raise ValueError("invalid AVP rotation")
    u, _, vt = np.linalg.svd(r)
    return u @ vt


def _twist(rotation: np.ndarray, axis: np.ndarray) -> float:
    """Signed short twist around a unit world axis, without an Euler chart."""
    quat = Rotation.from_matrix(rotation).as_quat()  # xyzw
    if quat[3] < 0:
        quat = -quat
    projected = float(quat[:3] @ axis)
    if math.hypot(projected, quat[3]) < 1e-6:
        raise ValueError("ambiguous forearm twist")
    return 2 * math.atan2(projected, quat[3])


class ForearmTwistController:
    """Only forearmWrist rotation drives J6. Invalid frames break integration.

    Angles are accumulated incrementally across +/-pi. Median filtering the
    unwrapped position rejects a single spurious pose and its opposite return
    without integrating a velocity bias. The detector discards idle motion.
    """

    def __init__(self, lower_rad: float, upper_rad: float, *, gain: float = 1.0,
                 max_roll_rad: float = math.pi / 2, diagnostics: bool = False):
        self.lower = lower_rad
        self.upper = upper_rad
        self.gain = gain
        self.max_roll = max_roll_rad
        self.diagnostics = diagnostics
        self.reset(0.0)

    def reset(self, q6_rad: float) -> None:
        """New calibration. Preserve the physical joint limits and roll envelope."""
        self.origin = float(q6_rad)
        self.minimum = max(self.lower, self.origin - self.max_roll)
        self.maximum = min(self.upper, self.origin + self.max_roll)
        self.invalidate(q6_rad)

    def hold_at(self, q6_rad: float) -> None:
        """Cancel a lead over the sender without changing the calibration."""
        self.goal = float(np.clip(q6_rad, self.minimum, self.maximum))

    def invalidate(self, hold_rad: float | None = None, *, reason: str = "") -> None:
        """Forget sensor history, never resume a twist across a missing interval."""
        if hold_rad is not None:
            self.hold_at(hold_rad)
        self.state = "INVALID"
        self.invalid_reason = reason
        self._previous = None
        self._positions = deque([0.0, 0.0], maxlen=3)
        self._filtered = 0.0
        self._recent = deque(maxlen=128)
        self.comparison_rad = np.zeros(3)  # wrist, forearmWrist, forearmArm

    def _onset(self, *, slow: bool) -> float:
        # Scan back from the newest increment. A slow turn can contain
        # short reversals from tracking noise, so compare 100 ms intervals
        # instead of requiring every individual frame to have the same sign.
        minimum_speed = SLOW_SPEED if slow else START_SPEED
        minimum_duration = SLOW_START_S if slow else START_S
        duration = travel = interval = movement = 0.0
        count = 0
        for dt, delta in reversed(self._recent):
            interval += dt
            movement += delta
            if slow and interval < STOP_S:
                continue
            if abs(movement) < SLOW_SPEED * interval * 0.5 or movement * travel < 0:
                break
            duration += interval
            travel += movement
            count += 1
            interval = movement = 0.0
        if (count >= 3 and duration >= minimum_duration
                and abs(travel) >= max(START_ANGLE, minimum_speed * duration)):
            return travel
        return 0.0

    def _intent(self, change: float, dt: float) -> float:
        self._recent.append((dt, change))
        if self.state == "HOLD":
            onset = self._onset(slow=False)
            self._slow = not onset
            if self._slow:
                onset = self._onset(slow=True)
            if onset:
                self.state = "ROTATING"
                self._recent.clear()
            return onset

        # Alternating tracking jitter can have a high instantaneous speed.
        # Look for net motion over the stop interval.
        span = sum(t for t, _ in self._recent)
        if span < STOP_S:
            return change
        while span - self._recent[0][0] >= STOP_S:
            span -= self._recent.popleft()[0]
        travel = sum(abs(d) for _, d in self._recent)
        net = abs(sum(d for _, d in self._recent))
        speed = net / span
        if speed >= START_SPEED:
            self._slow = False
        if net < 0.5 * travel or speed < (SLOW_SPEED if self._slow else STOP_SPEED):
            self.state = "HOLD"
            self._recent.clear()
            return 0.0
        return change

    def update(self, hand: np.ndarray, axis: np.ndarray | None, received_ns: int) -> float:
        """Consume one distinct frame. A new baseline always contributes zero."""
        if (axis is None or hand.ndim != 3 or hand.shape[0] < 27
                or hand.shape[1:] != (4, 4)):
            self.invalidate(reason="missing forearm axis")
            return self.goal
        try:
            axis = np.asarray(axis, dtype=float)
            if axis.shape != (3,) or not math.isclose(float(axis @ axis), 1, abs_tol=1e-6):
                raise ValueError("invalid forearm direction")
            distal = checked_rotation(hand[25, :3, :3])
            previous = self._previous
            if previous is not None:
                elapsed = received_ns - previous[0]
                if elapsed <= 0:
                    raise ValueError("non-increasing forearm timestamp")
                if elapsed > MAX_GAP_NS:
                    self.invalidate()
                    previous = None
            if previous is None:
                self.state = "HOLD"
                self.invalid_reason = ""
            else:
                _, prev_axis, prev_rotation = previous
                if float(axis @ prev_axis) < math.cos(MAX_SWING):
                    raise ValueError("forearm direction jumped")
                swing = rotation_from_two_unit_vectors(prev_axis, axis)
                residual = distal @ (swing @ prev_rotation).T
                dt = elapsed * 1e-9
                delta = _twist(residual, axis)
                if (np.trace(residual) < 1 + 2 * math.cos(MAX_SWING)
                        or abs(delta) > min(MAX_STEP, dt * MAX_TWIST_SPEED)):
                    raise ValueError("forearm rotation jumped")
                if self.diagnostics:
                    self.comparison_rad[1] += delta
                    for slot, joint in ((0, 0), (2, 26)):
                        try:
                            current = checked_rotation(hand[joint, :3, :3])
                            self.comparison_rad[slot] += _twist(
                                current @ (swing @ self._other[slot]).T, axis
                            )
                        except (ValueError, np.linalg.LinAlgError):
                            self.comparison_rad[slot] = np.nan
                self._positions.append(self._positions[-1] + delta)
                filtered = median(self._positions)
                step = self._intent(filtered - self._filtered, dt)
                self._filtered = filtered
                # Discard excess travel at the limit, including on direction reversal.
                step = float(np.clip(self.gain * step, -MAX_STEP, MAX_STEP))
                self.goal = float(np.clip(self.goal + step, self.minimum, self.maximum))
            self._previous = (received_ns, axis.copy(), distal)
            if self.diagnostics:
                self._other = {j: hand[k, :3, :3].copy() for j, k in ((0, 0), (2, 26))}
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.invalidate(reason=str(exc))
        return self.goal
