"""Join the selected arm and hand inputs under the existing frame gate."""

from dataclasses import dataclass
import time

import numpy as np

from sg100_teleop.tracking.avp_source import get_hand_from_tracking


@dataclass(frozen=True)
class ArmHandFrame:
    frame_sequence: int
    received_monotonic_ns: int
    right_hand_valid: bool
    hand: np.ndarray | None
    wrist: np.ndarray | None
    avp_arm_skeleton: np.ndarray | None
    arm_paused: bool


class ArmHandSources:
    def __init__(self, *, meta=None, glove=None, timeout_s: float):
        self.meta = meta
        self.glove = glove
        self.timeout_ns = int(timeout_s * 1e9)
        self._glove_sample = None
        self._identity = None
        self._frame = None

    def start(self):
        if self.glove is not None:
            self.glove.start()
        if self.meta is not None:
            self.meta.start()

    def close(self):
        try:
            if self.glove is not None:
                self.glove.close()
        finally:
            if self.meta is not None:
                self.meta.close()

    def get_latest(self, avp, now_ns: int | None = None) -> ArmHandFrame:
        avp_stamp = getattr(avp, "received_monotonic_ns", None)
        avp_id = getattr(avp, "frame_sequence", None)
        avp_joints = (
            get_hand_from_tracking(avp, side="right")
            if avp_id is not None and getattr(avp, "right_hand_valid", None) is True
            else None
        )
        arm_paused = False
        if self.meta is None:
            arm_skeleton = avp_joints
            wrist = avp_joints[0] if avp_joints is not None else None
            arm_stamp, arm_id = avp_stamp, avp_id
        else:
            sample = self.meta.get_latest()
            arm_skeleton = None
            wrist = sample.wrist if sample is not None else None
            arm_stamp = sample.received_monotonic_ns if sample is not None else None
            arm_id = sample.sequence if sample is not None else None
            arm_paused = sample.paused if sample is not None else True

        if self.glove is None:
            hand, hand_stamp, hand_id = avp_joints, avp_stamp, avp_id
        else:
            newest = self.glove.poll()
            if newest is not None:
                self._glove_sample = newest
            sample = self._glove_sample
            hand = sample.hand if sample is not None and sample.valid else None
            hand_stamp = sample.received_monotonic_ns if sample is not None else None
            hand_id = sample.sequence if sample is not None else None

        stamps = (arm_stamp, hand_stamp)
        if now_ns is None:
            now_ns = time.monotonic_ns()
        valid = wrist is not None and hand is not None and all(
            stamp is not None and 0 <= now_ns - stamp <= self.timeout_ns for stamp in stamps
        )
        identity = (arm_id, hand_id, stamps, valid, arm_paused)
        if identity != self._identity:
            sequence = 1 if self._frame is None else self._frame.frame_sequence + 1
            received = min(stamps) if all(stamp is not None for stamp in stamps) else 0
            self._frame = ArmHandFrame(sequence, received, valid, hand, wrist, arm_skeleton, arm_paused)
            self._identity = identity
        return self._frame
