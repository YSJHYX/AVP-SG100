"""Join the selected arm and hand inputs under the existing frame gate."""

from dataclasses import dataclass
import time

import numpy as np

from sg100_teleop.tracking.avp_source import get_hand_from_tracking


_INPUT_HINTS = {
    "position_source_is_not_right_touch": "Unity 未选中实体右 Touch，请唤醒手柄并确认 Quest Link 使用控制器",
    "right_touch_not_tracked": "右 Touch 未被追踪，请让头显看到手柄",
    "right_touch_position_or_rotation_invalid": "右 Touch 位姿不完整，请检查头显追踪",
    "position_rotation_device_mismatch": "请在 Unity 中将位置和旋转绑定到同一个右 Touch",
    "TCP_DISCONNECTED": "Unity 连接已断开，请恢复 Play 后重新启动遥操作",
    "G7_STATUS_2": "手套在线但手指未被追踪，请检查指套和手背磁源位置，抬手并活动五指",
    "G7_STATUS_3": "手套位姿解算不稳定",
    "G7_OFFLINE": "请检查手套连接",
    "NO_FRAME": "尚未收到数据",
    "STALE": "数据已超时",
    "PAUSED": "位姿有效，机械臂跟随已暂停",
}


def describe_inputs(status: dict[str, str]) -> str:
    def describe(code):
        hint = _INPUT_HINTS.get(code)
        return f"{code}（{hint}）" if hint else code

    return " | ".join(f"{name}={describe(code)}" for name, code in status.items())


@dataclass(frozen=True)
class ArmHandFrame:
    frame_sequence: int
    received_monotonic_ns: int
    right_hand_valid: bool
    hand: np.ndarray | None
    wrist: np.ndarray | None
    avp_arm_skeleton: np.ndarray | None
    arm_paused: bool
    arm_reason: str = ""
    hand_reason: str = ""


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

    def input_status(self) -> dict[str, str]:
        """Describe the last poll without reading either device again."""
        frame = self._frame
        arm = hand = "NO_FRAME"
        if frame is not None:
            arm = frame.arm_reason or ("PAUSED" if frame.arm_paused else "OK")
            hand = frame.hand_reason or "OK"
        return {
            "Meta" if self.meta is not None else "AVP arm": arm,
            "G7" if self.glove is not None else "AVP hand": hand,
        }

    def _invalid_reason(self, pose, stamp, now_ns, reason):
        if stamp is None:
            return reason or "NO_FRAME"
        if not 0 <= now_ns - stamp <= self.timeout_ns:
            return "STALE"
        if pose is None:
            return reason or "INVALID_POSE"
        return ""

    def get_latest(self, avp, now_ns: int | None = None) -> ArmHandFrame:
        avp_stamp = getattr(avp, "received_monotonic_ns", None)
        avp_id = getattr(avp, "frame_sequence", None)
        avp_joints = (
            get_hand_from_tracking(avp, side="right")
            if avp_id is not None and getattr(avp, "right_hand_valid", None) is True
            else None
        )
        arm_paused = False
        arm_reason = hand_reason = ""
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
            arm_reason = (getattr(sample, "reason", "") if sample is not None
                          else getattr(self.meta, "no_sample_reason", "NO_FRAME"))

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
            hand_reason = getattr(sample, "reason", "")

        stamps = (arm_stamp, hand_stamp)
        if now_ns is None:
            now_ns = time.monotonic_ns()
        arm_reason = self._invalid_reason(wrist, arm_stamp, now_ns, arm_reason)
        hand_reason = self._invalid_reason(hand, hand_stamp, now_ns, hand_reason)
        valid = not arm_reason and not hand_reason
        identity = (arm_id, hand_id, stamps, arm_reason, hand_reason, arm_paused)
        if identity != self._identity:
            sequence = 1 if self._frame is None else self._frame.frame_sequence + 1
            received = min(stamps) if all(stamp is not None for stamp in stamps) else 0
            self._frame = ArmHandFrame(sequence, received, valid, hand, wrist, arm_skeleton,
                                       arm_paused, arm_reason, hand_reason)
            self._identity = identity
        return self._frame
