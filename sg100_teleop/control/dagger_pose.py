"""Read the absolute-radian emergency-stop snapshot used for DAgger starts."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math

from sg100_teleop.sim.combined_robot_layout import SG100_JOINT_ORDER


ARM_JOINT_NAMES = tuple(f"joint_{i}" for i in range(1, 7))
MAX_POSE_BYTES = 12 * 1024


def _finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _ordered_angles(value, prefix, expected):
    names = value.get(f"{prefix}_joint_names")
    angles = value.get(f"{prefix}_joint_angles_rad")
    if (not isinstance(names, list) or len(names) != len(expected)
            or any(not isinstance(name, str) for name in names)
            or set(names) != set(expected)):
        raise ValueError(f"{prefix}_joint_names 必须完整包含且不重复：{', '.join(expected)}")
    if (not isinstance(angles, list) or len(angles) != len(expected)
            or any(not _finite_number(angle) for angle in angles)):
        raise ValueError(f"{prefix}_joint_angles_rad 必须为 {len(expected)} 个有限数值（rad）")
    return tuple(float(angles[names.index(name)]) for name in expected)


@dataclass(frozen=True)
class DaggerPose:
    arm: tuple[float, ...]
    hand: tuple[float, ...]

    @classmethod
    def parse(cls, value):
        if not isinstance(value, dict):
            raise ValueError("姿态 JSON 顶层必须为对象")
        if type(value.get("schema_version")) is not int or value["schema_version"] != 1:
            raise ValueError("姿态 JSON 需要 schema_version=1")
        if value.get("unit") != "rad" or value.get("angle_type") != "absolute_joint_position":
            raise ValueError("姿态必须使用 rad 单位的 absolute_joint_position 绝对关节角")
        if "snapshot_complete" in value and value["snapshot_complete"] is not True:
            raise ValueError("姿态快照不完整，请选择完整的臂手关节快照")
        return cls(_ordered_angles(value, "arm", ARM_JOINT_NAMES),
                   _ordered_angles(value, "hand", tuple(SG100_JOINT_ORDER)))

    @classmethod
    def read(cls, content: bytes):
        if len(content) > MAX_POSE_BYTES:
            raise ValueError("姿态 JSON 文件不能超过 12 KiB")
        try:
            value = json.loads(content.decode("utf-8-sig"))
        except (UnicodeError, ValueError, RecursionError) as exc:
            raise ValueError("文件必须为有效的 UTF-8 JSON") from exc
        return cls.parse(value)

    def payload(self):
        # Only the two explicitly named measured-angle arrays are used. Never
        # substitute state17_rad or hand_last_command_rad for missing feedback.
        return {"schema_version": 1, "unit": "rad", "angle_type": "absolute_joint_position",
                "arm_joint_names": list(ARM_JOINT_NAMES), "hand_joint_names": list(SG100_JOINT_ORDER),
                "arm_joint_angles_rad": list(self.arm), "hand_joint_angles_rad": list(self.hand)}
