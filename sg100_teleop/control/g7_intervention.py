"""Offline only. Feed simulated canonical feedback and 30 Hz policy decisions."""
from dataclasses import dataclass
import numpy as np

from .closure_conditioner import ClosureSignalConditioner
from .joint_command_filter import JointCommandFilter
from .grasp_mode import (GraspMode, GraspModeController, PINCH_J2_TRAVEL_RAD,
                         CLAW_GRIPPER_TRAVEL_RAD, PINCH_ACTIVE_JOINTS,
                         CLAW_GRIPPER_ACTIVE_JOINTS)
from sg100_teleop.tracking.g7_source import G7HandSource
from sg100_teleop.robot.sg100_driver import SG100HardwareMap


# Matches run_avp_arm_hand_sim.py. Key 4 selects SCRIPT, not a G7 morphology.
MODE_KEYS = {"1": GraspMode.FREE, "2": GraspMode.HAND, "3": GraspMode.CLAW,
             "5": GraspMode.PINCH, "6": GraspMode.TWO_FINGER}


# The policy, not a planned move, brings the arm back, so home is a
# neighbourhood of the initial arm state rather than an exact pose.
HOME_TOLERANCE_RAD = 0.10


# Inference leaves the hand wherever the policy's last command put it. For a policy
# trained in a mode that is the mode's posture without being its preset pose, so a
# takeover asks nothing of the posture: nothing moves at the change of hands, the
# joints the mode holds keep what the policy left, and each joint the closure
# drives continues from its own position.
TAKEOVER_ANCHORING = "two_sided"
# How the human's closure meets the preset once the hand is anchored, at a takeover
# or after a mode switch. "two_sided": closure 0 opens the hand fully and 1 closes
# it fully, linearly through the anchor point, so a correction can always release
# and always finish the pinch, whatever posture the policy left. The gain on each
# side is set by how far the anchor sits from that end, so the human's closure at
# the anchor should stay near the hand's; a hand already fully open at the anchor
# cannot be opened further. "relative": the preset sees the human's closure plus a
# constant; smooth, but it loses one end of the travel whenever the human's closure
# at the anchor differs from the hand's.


# The glove SDK thread decodes frames while the caller runs, so a frame can be
# decoded between the caller's ``now`` and the poll inside the tick. Such a
# frame is newer than the tick, not stale; one further ahead is a clock fault.
GLOVE_DECODE_SLACK_NS = 66_666_667


@dataclass
class Feedback:
    stamp: int
    state: np.ndarray
    effective_hand: np.ndarray
    mode: GraspMode
    canonical_valid: bool
    healthy: bool


class OfflineIntervention:
    def __init__(self, source, controller, home, finish_mode=GraspMode.HAND):
        if not isinstance(source, G7HandSource) or controller.backend is not None:
            raise ValueError("G7 input-only controller required")
        self.source = source
        self.controller = controller
        self.home = np.asarray(home).copy()
        if self.home.shape != (6,) or not np.isfinite(self.home).all():
            raise ValueError("invalid initial arm state")
        self.finish_mode = GraspMode(finish_mode)
        self.phase = "waiting"
        self.rows = []
        self.conditioner = ClosureSignalConditioner()
        self.last_tick = None
        self.sequence = None
        self.pending = None
        self.last_target = None
        self.limits = SG100HardwareMap()
        # Built off the control tick: each controller parses the hardware map YAML.
        # Its mode is only known at takeover, so it is set there, not in a new object.
        self.shape = GraspModeController()
        self.finishing = False
        self.recording_started = False
        self.events = []
        self.takeover = {}
        self.generation = 0
        self.transition_filter = JointCommandFilter(11)
        # Corrections use the production filter of the AVP line, so a recorded
        # command is the effective one there too.
        self.correction_filter = JointCommandFilter(11)
        self.posture_offset = np.zeros(11)
        self.anchor_closure, self.anchor_held = 0.0, 0.0
        self.anchors = {}
        self.preset_zero = self.preset_one = None
        self.takeover_posture = None

    def at_home(self, arm):
        return bool(np.allclose(arm, self.home, atol=HOME_TOLERANCE_RAD, rtol=0))

    def _driven(self, mode):
        """The joints the mode's closure drives; everything else the mode holds or leaves alone."""
        return {GraspMode.PINCH: PINCH_ACTIVE_JOINTS, GraspMode.CLAW: CLAW_GRIPPER_ACTIVE_JOINTS}.get(mode, ())

    def _anchor(self, hand, closure, mode):
        """Remember where the hand is: the closure the human shows now holds every joint the mode drives."""
        self.anchor_closure = float(closure)
        base = np.zeros(11)
        self.preset_zero = self.shape.apply(base, dt_s=0, pinch_closure=0.0)
        self.preset_one = self.shape.apply(base, dt_s=0, pinch_closure=1.0)
        self.anchors = {name: float(np.clip((hand[self.shape.index_of[name]] - self.preset_zero[self.shape.index_of[name]])
                                            / (self.preset_one[self.shape.index_of[name]] - self.preset_zero[self.shape.index_of[name]]),
                                            0.0, 1.0)) for name in self._driven(mode)}
        self.anchor_held = self.anchors.get("index_j2", 0.0)

    def _coupling(self, closure, name="index_j2"):
        """The closure joint ``name``'s preset sees for a human closure. It passes through the anchor."""
        c0, held = self.anchor_closure, self.anchors.get(name, 0.0)
        if TAKEOVER_ANCHORING == "relative":
            return closure + held - c0
        if closure < c0:
            return held * closure / c0
        if c0 < 1.0:
            return held + (1.0 - held) * (closure - c0) / (1.0 - c0)
        return held

    def _driven_target(self, name, closure):
        """The preset's value of a closure-driven joint for a human closure, anchored on the hand."""
        i = self.shape.index_of[name]
        return self.preset_zero[i] + (self.preset_one[i] - self.preset_zero[i]) * self._coupling(closure, name)

    def _inherited(self, closure):
        """What the policy left that the preset does not reproduce. The mode's held joints keep it. On
        the closure-driven joints only an excess beyond the preset's travel is left, held at the anchor
        and let go linearly towards both ends, so the hand still opens and closes fully there."""
        weight = np.ones(11)
        c0, c = self.anchor_closure, float(np.clip(closure, 0.0, 1.0))
        towards = min(c / c0 if c0 > 0 else 1.0, (1.0 - c) / (1.0 - c0) if c0 < 1.0 else 1.0)
        for name in self._driven(self.shape.mode):
            weight[self.shape.index_of[name]] = towards
        return self.posture_offset * weight

    def _begin_transition(self, fb, closure, now, key):
        """Converge onto the posture of the requested mode."""
        self.previous = fb.mode
        self.pending = MODE_KEYS[key]
        self.requested = now
        self.mode_key = key
        self.transition_closure = self._coupling(closure)
        self.transition_candidate = self.last_target.copy()
        self.transition_filter.reset(fb.effective_hand)
        self.shape.set_mode(MODE_KEYS[key])
        self.phase = "switching" if self.finishing else "mode_switching"

    def tick(self, now, policy, feedback, key=""):
        if self.phase in ("fault", "finished"):
            raise RuntimeError("session closed")
        try:
            return self._step(now, np.asarray(policy), feedback, key)
        except Exception:
            self.phase = "fault"
            raise

    def _step(self, now, policy, fb, key):
        if (not fb.healthy or not fb.canonical_valid or not 0 <= now - fb.stamp <= 100_000_000
                or policy.shape != (17,) or fb.state.shape != (17,) or fb.effective_hand.shape != (11,)
                or not np.isfinite([policy, fb.state]).all() or not np.isfinite(fb.effective_hand).all()
                or self.last_tick is not None and not 0 < now - self.last_tick <= 66_666_667):
            raise RuntimeError("unsafe or stale state")
        self.last_tick = now
        sample = self.source.poll()
        if sample is None:
            raise RuntimeError("G7 unavailable: no new frame")
        if not sample.valid:
            raise RuntimeError(f"G7 unavailable: {sample.reason or 'invalid frame'}")
        age = now - sample.received_monotonic_ns
        if not -GLOVE_DECODE_SLACK_NS <= age <= 100_000_000:
            raise RuntimeError(f"G7 unavailable: age {age / 1e6:.1f} ms")
        epoch, seq = sample.sequence
        if self.sequence and (epoch != self.sequence[0] or seq <= self.sequence[1]):
            raise RuntimeError("G7 discontinuity")
        self.sequence = sample.sequence
        # Glove freshness is judged at the decode time when that is later than the tick.
        glove_now = max(now, sample.received_monotonic_ns)
        self.controller.ingest(sample, glove_now)
        if not self.controller.fresh(glove_now) or self.controller.estopped or key in ("D", "E"):
            raise RuntimeError("control disabled")
        raw = self.controller.q_goal
        closure = self.conditioner.update(self.controller.index_flexion)
        if self.phase == "waiting":
            if fb.mode == GraspMode.TWO_FINGER:
                raise RuntimeError("mode requires initialization")
            self.shape.set_mode(fb.mode)
            self.origin = fb.effective_hand.copy()
            self.raw_anchor = raw.copy()
            self._anchor(self.origin, closure, fb.mode)
            # Where the mode's own preset would put the hand through index_j2. Reported, not asked for.
            preset = self.shape.apply(self.origin, dt_s=0, pinch_closure=self._coupling(closure))
            posture = preset.copy()
            for name in self._driven(fb.mode):
                posture[self.shape.index_of[name]] = self._driven_target(name, closure)
            self.takeover = dict(mode=fb.mode.value,
                                 deviation_rad=float(np.max(np.abs(preset - self.origin))),
                                 requested_stamp=now, anchoring=TAKEOVER_ANCHORING,
                                 anchor_closure=self.anchor_closure, anchor_held=self.anchor_held,
                                 closure_mismatch=self.anchor_held - self.anchor_closure)
            self.phase = "armed"
            # Preset(c) + offset passes through the posture the policy left at c = closure, joint by
            # joint. A joint the policy pushed past the canonical range, which the vendor's range
            # allows by less than 0.2 degrees, is brought back onto the range; that is the only motion.
            legal = np.clip(self.origin, self.limits.lower_rad, self.limits.upper_rad)
            self.posture_offset = legal - posture
            self.takeover.update(
                applied_stamp=now,
                inherited_offset_rad=float(np.max(np.abs(self.posture_offset))),
                clamped_rad=float(np.max(np.abs(legal - self.origin))))
            self.correction_filter.reset(legal)
            self.takeover_posture = legal
        if self.last_target is not None and not np.allclose(fb.effective_hand, self.last_target, atol=.001, rtol=0):
            raise RuntimeError("command not acknowledged")
        if not np.allclose(fb.state[6:], fb.effective_hand, atol=.01, rtol=0):
            raise RuntimeError("pose mismatch")
        home = self.at_home(fb.state[:6])
        event = None
        if self.pending is not None:
            if self.finishing and not home:
                raise RuntimeError("left initial position")
            if fb.mode not in (self.pending, self.previous):
                raise RuntimeError("unexpected mode")
        elif fb.mode != self.shape.mode:
            raise RuntimeError("unexpected mode")
        if key == "4":
            raise ValueError("4 selects SCRIPT, unavailable for G7-only DAgger")
        if key == "done" and self.phase == "correcting":
            self.phase = "returning"
            self.finishing = True
        mode_key = MODE_KEYS.get(key)
        allowed = (self.phase in ("armed", "correcting") or
                   self.phase == "returning" and home and mode_key == self.finish_mode)
        if mode_key is not None and allowed and self.pending is None:
            self._begin_transition(fb, closure, now, key)
        if self.pending is not None:
            desired = self.shape.apply(self.transition_candidate, dt_s=1/30,
                                       pinch_closure=self.transition_closure)
            if self.shape.mode == GraspMode.TWO_FINGER:
                i = self.shape.index_of["index_j1"]
                desired[i] = np.clip(desired[i],self.limits.lower_rad[i],self.limits.upper_rad[i])
            target = self.transition_filter.update(desired,1/30)
            if (fb.mode == self.pending and fb.stamp > self.requested
                    and np.allclose(fb.effective_hand,desired,atol=.001,rtol=0)
                    and np.allclose(target,desired,atol=.001,rtol=0)):
                self.generation += 1
                event = dict(key=self.mode_key, mode=fb.mode.value,
                             requested_stamp=self.requested, applied_stamp=now,
                             generation=self.generation, hand_source="preset")
                self.events.append(event)
                self.pending = None
                self.phase = "confirmed" if self.finishing else "correcting"
                self.origin = target.copy()
                self.raw_anchor = raw.copy()
                self._anchor(self.origin, closure, fb.mode)
                self.correction_filter.reset(target)
                # A requested switch lands on the preset itself, so nothing is inherited any more.
                self.posture_offset = np.zeros(11)
        else:
            candidate = self.last_target if self.phase == "confirmed" else self.origin + (raw - self.raw_anchor)
            desired = self.shape.apply(candidate, dt_s=1/30, pinch_closure=self._coupling(closure))
            if self.shape.mode == GraspMode.TWO_FINGER:
                i = self.shape.index_of["index_j1"]
                desired[i] = np.clip(desired[i],self.limits.lower_rad[i],self.limits.upper_rad[i])
            for name in self._driven(self.shape.mode):
                desired[self.shape.index_of[name]] = self._driven_target(name, closure)
            # What is inherited stays legal.
            inherited = self._inherited(closure)
            desired = np.where(inherited != 0.0,
                               np.clip(desired + inherited, self.limits.lower_rad, self.limits.upper_rad),
                               desired)
            # The latch of the shared conditioner releases a grip in one step; the filter
            # turns it into the same 4 rad/s ramp the AVP line commands and records.
            target = self.correction_filter.update(desired,1/30)
        if self.shape.mode == GraspMode.TWO_FINGER and self.pending is not None:
            i = self.shape.index_of["index_j1"]
            target[i] = np.clip(target[i],self.limits.lower_rad[i],self.limits.upper_rad[i])
        if ((target < self.limits.lower_rad).any() or (target > self.limits.upper_rad).any()
                or np.max(np.abs(target - fb.effective_hand)) > .14):
            raise RuntimeError("unsafe hand target")
        # While armed, motion is measured from the takeover posture, so bringing a joint back onto
        # the canonical range is not a correction.
        reference = self.takeover_posture if self.phase == "armed" else fb.effective_hand
        changed = not np.allclose(target, reference, atol=1e-6, rtol=0)
        if self.phase == "armed" and changed:
            self.phase = "correcting"
        correction = self.phase == "correcting" and changed and event is None
        if correction:
            self.recording_started = True
        if self.recording_started:
            transition = self.pending is not None or event is not None
            self.rows.append(dict(stamp=now, mode=fb.mode.value, phase=self.phase,
                                  observation=fb.state.copy(), hand=target.copy(), arm_source="policy",
                                  hand_source="preset" if transition or self.phase == "confirmed" else "g7",
                                  mode_event=event, generation=self.generation,
                                  supervised=correction and not transition, training_ready=False))
        if key == "stop" and self.phase == "confirmed" and home:
            self.phase = "finished"
        self.last_target = target.copy()
        return np.concatenate((policy[:6], target))

    def windows(self, horizon):
        if horizon < 1:
            raise ValueError("positive horizon required")
        for i in range(len(self.rows) - horizon + 1):
            rows = self.rows[i:i+horizon]
            if all(r["supervised"] and r["mode"] == rows[0]["mode"] and r["generation"] == rows[0]["generation"] for r in rows):
                yield rows


def expert_mask(row, index_of):
    """No policy arm, fixed morphology joints or preset transition labels."""
    from .grasp_mode import PINCH_ACTIVE_JOINTS, CLAW_GRIPPER_ACTIVE_JOINTS
    mode = GraspMode(row["mode"])
    if mode == GraspMode.PINCH:
        names = PINCH_ACTIVE_JOINTS
    elif mode == GraspMode.CLAW:
        names = CLAW_GRIPPER_ACTIVE_JOINTS
    elif mode == GraspMode.HAND:
        names = [name for name in index_of if name not in ("index_j1", "little_j1")]
    elif mode == GraspMode.TWO_FINGER:
        names = [name for name in index_of if name not in ("thumb_j1", "index_j1", "little_j1")]
    else:
        names = index_of
    active = [index_of[name] for name in names]
    return [False]*6 + [i in active and bool(row["supervised"]) for i in range(11)]
