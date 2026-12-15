"""Metacarpal-free pinch closure for the G7 glove. Offline; PINCH input only.

AVP derives the CLAW/PINCH closure from the index MCP bend, which needs the
index metacarpal. G7 has no metacarpal sensors, ``g7_joints_to_hand`` guesses
them along the palm axis, and on a real pinch the resulting angle neither
reaches the AVP endpoints nor stays monotone. The thumb tip - index tip
aperture needs two points and reaches the pad distance at contact.

The aperture goes through the same unidirectional normalization as every AVP
feature (neutral -> 0, active -> 1, clipped), so closure stays the dimensionless
quantity that ClosureSignalConditioner and the grasp presets already consume:

    c = clip((d - d_neutral) / (d_active - d_neutral), 0, 1)

Equivalence with an angle-based closure: with L = |knuckle -> index tip| and
R = |knuckle -> thumb tip|, the law of cosines gives

    d^2 = L^2 + R^2 - 2 L R cos(psi),

psi being the angle at the index knuckle between the two tips. For L ~ R,
d = 2 L sin(psi / 2): within 5 % of L psi up to psi = 60 deg and within 10 %
up to 90 deg, so a closure linear in the aperture is nearly linear in the
pinch angle (take_01: at most 0.06 apart, rms 0.02-0.03, over five pinches).
Both endpoints are exact by construction, and every recorded joint value is a
function of c alone, so the range guarantee of the preset is kept: index_j2
in [0, PINCH_J2_TRAVEL_RAD], thumb_j2 in [-2.0, -30 deg].
"""

from __future__ import annotations

import numpy as np

from sg100_teleop.hand.hand_calibration import UnidirectionalCalibration
from sg100_teleop.run_hand_teleop import DirectHandController

# Rows of the 25-point hand that g7_joints_to_hand emits (AVP layout).
THUMB_TIP, INDEX_KNUCKLE, INDEX_TIP = 4, 6, 9


def _points(hand) -> np.ndarray:
    hand = np.asarray(hand, dtype=np.float64)
    if hand.shape != (25, 4, 4):
        raise ValueError("aperture needs the 25-point hand")
    points = hand[[THUMB_TIP, INDEX_KNUCKLE, INDEX_TIP], :3, 3]
    if not np.isfinite(points).all():
        raise ValueError("aperture needs finite tip positions")
    return points


def aperture_m(hand) -> float:
    """Distance between the thumb tip and the index tip, in metres.

    Two points and no palm frame: rigid motion of the hand cancels, and the
    guessed metacarpals play no part.
    """
    thumb, _, index = _points(hand)
    return float(np.linalg.norm(index - thumb))


def pinch_angle_deg(hand) -> float:
    """Angle at the index knuckle between the two tips, law of cosines.

    Diagnostic only: it is the angle the aperture is proportional to.
    """
    thumb, knuckle, index = _points(hand)
    to_thumb, to_index = thumb - knuckle, index - knuckle
    cosine = np.dot(to_thumb, to_index) / (np.linalg.norm(to_thumb) * np.linalg.norm(to_index))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


class G7PinchClosure:
    """Aperture through the AVP unidirectional normalization, neutral -> 0, active -> 1."""

    def __init__(self, *, neutral_m: float, active_m: float) -> None:
        neutral_m, active_m = float(neutral_m), float(active_m)
        if not np.isfinite([neutral_m, active_m]).all() or not 0.0 <= active_m < neutral_m:
            raise ValueError("aperture calibration needs 0 <= active < neutral, in metres")
        self.calibration = UnidirectionalCalibration(neutral=neutral_m, active=active_m)

    def __call__(self, hand) -> float:
        return self.calibration.normalize(aperture_m(hand))


class ApertureClosureController(DirectHandController):
    """The same chain, with the closure taken from the G7 aperture, not the AVP MCP bend."""

    def __init__(self, *args, closure: G7PinchClosure, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.closure = closure
        self.last_aperture_m = None  # the last aperture the closure was computed from

    def ingest(self, sample, now_ns) -> None:
        super().ingest(sample, now_ns)
        if sample is not None and self.q_goal is not None:  # the retargeter accepted this very hand
            self.last_aperture_m = aperture_m(sample.hand)
            self.index_flexion = self.closure(sample.hand)
