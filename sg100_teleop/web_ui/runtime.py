"""One workstation owner, independent robot process, existing RAW controller."""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import uuid
from zoneinfo import ZoneInfo

import numpy as np
import yaml

from sg100_teleop.calibration.io import calibration_from_dict
from sg100_teleop.data_collection.episode_controller import EpisodeController, EpisodeState
from sg100_teleop.control.dagger_pose import DaggerPose
from .channel import ControlClient, write_json
from .preview import PreviewHub


ROOT = Path(__file__).resolve().parents[2]
CALIBRATION_DIR = ROOT / "sg100_teleop/config"
MODES = ("free", "hand", "claw", "script", "pinch", "two_finger")


def _is_avp_calibration(path: Path) -> bool:
    if path.suffix.lower() not in (".yaml", ".yml"):
        return False
    try:
        if path.is_symlink() or not path.is_file():
            return False
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        metadata = data.get("metadata", {})
        if metadata.get("device") != "apple_vision_pro" or metadata.get("hand") != "right":
            return False
        calibration_from_dict(data)
    except (OSError, yaml.YAMLError, ValueError, TypeError, AttributeError, KeyError, OverflowError):
        # One incomplete or incompatible profile must not hide the others.
        return False
    return True


def avp_calibration_files() -> list[str]:
    """Discover right-hand profiles by source, including custom --output names."""
    return sorted(path.name for path in CALIBRATION_DIR.glob("*") if _is_avp_calibration(path))


def json_safe(value):
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list, deque)):
        return [json_safe(v) for v in value]
    if isinstance(value, np.generic):
        return json_safe(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


@dataclass
class StationConfig:
    avp_ip: str = "192.168.2.106"
    calibration_file: str = "avp_right_calibration.yaml"
    arm_ip: str = "192.168.1.18"
    hand_port: str = "/dev/ttyUSB0"
    head_serial: str = ""
    wrist_serial: str = ""
    hand_sdk_dir: str = ""
    instruction: str = "Place the motor support bracket into the fixture."
    output_dir: str = "recording/vla_raw"
    origin_position: bool = True

    @classmethod
    def parse(cls, value):
        if not isinstance(value, dict):
            raise ValueError("工位配置必须为 JSON 对象")
        unknown = value.keys() - cls.__dataclass_fields__.keys()
        if unknown:
            message = f"未知工位配置字段：{', '.join(sorted(unknown))}"
            if unknown & {"arm_source", "hand_source", "meta_port", "glove_port"}:
                message += "。Biyi 工作台仅支持 Vision Pro，请用 --config 指定独立的 AVP 工位配置文件"
            raise ValueError(message)
        config = cls(**value)
        for name in cls.__dataclass_fields__:
            item = getattr(config, name)
            if name == "origin_position":
                if type(item) is not bool:
                    raise ValueError("回初始位必须为布尔值")
            elif not isinstance(item, str) or len(item) > 2048:
                raise ValueError(f"无效配置: {name}")
            else:
                setattr(config, name, item.strip())
        if not config.instruction or not config.output_dir:
            raise ValueError("任务指令和保存目录不能为空")
        return config

    def output_path(self):
        path = Path(self.output_dir).expanduser()
        return path.resolve() if path.is_absolute() else (ROOT / path).resolve()

    def calibration_path(self) -> Path:
        # Check the directory again just before use. A saved file can be removed
        # between sessions, in which case the UI must still open for reselection.
        path = CALIBRATION_DIR / self.calibration_file
        if path.name != self.calibration_file or not _is_avp_calibration(path):
            raise ValueError("AVP 右手标定文件不存在或无效，请刷新页面后重新选择")
        return path


class Workstation:
    def __init__(self, config_path: str | Path, *, demo=False, settle_seconds=.75, demo_interlock=None,
                 station_lock=False):
        self.config_path = Path(config_path)
        self.demo = demo
        self.station_lock = bool(station_lock)
        self.settle_seconds = settle_seconds
        self.config = StationConfig(output_dir="recording/ui-demo/vla_raw" if demo else "recording/vla_raw")
        if self.config_path.exists():
            self.config = StationConfig.parse(json.loads(self.config_path.read_text()))
        self.controller = None
        self.telemetry = None
        self.cameras = {}
        self.preview = None
        self.client = None
        self.process = None
        self.log_handle = None
        self.log_path = None
        self.phase = "STOPPED"
        self.message = "选择任务并准备设备"
        self.events = deque(maxlen=100)
        self.saved = deque(maxlen=100)
        self.saved_count = 0
        self._fps = {}
        self._station_lock = None
        self.takeover_stage = "idle"
        self.demo_interlock = demo_interlock
        self.takeover_authority = None
        if demo_interlock is not None:
            from sg100_teleop.control.station_authority import STATION
            if not demo or Path(demo_interlock).resolve() == STATION.resolve():
                raise ValueError("模拟仲裁只能使用独立的测试工位")
        self.takeover_lock = threading.RLock()
        self.operation_lock = threading.Lock()
        self.stop_generation = 0
        self.episode_anchor = False
        self._dagger_pose = None
        self._consumed_dagger_pose_id = None
        self._episode_dagger = False

    def event(self, message):
        self.message = message
        self.events.append({"time": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds"), "message": message})

    def configure(self, value):
        if self.controller is not None:
            raise RuntimeError("请先关闭本轮设备再修改工位配置")
        config = StationConfig.parse(value)
        if not self.demo or config.calibration_file != self.config.calibration_file:
            config.calibration_path()
        if self.demo:
            # Offline data must never land in the production default folder.
            if config.output_path() == (ROOT / "recording/vla_raw").resolve():
                raise ValueError("演示数据请使用独立保存目录")
        self.config_path.parent.mkdir(parents=True, exist_ok=True)
        write_json(self.config_path, asdict(config))
        self.config = config
        self.event(f"工位配置已保存，标定文件为 {config.calibration_file}")

    def select_calibration(self, filename):
        self.configure({**asdict(self.config), "calibration_file": filename})

    def start(self):
        if self.controller is not None:
            raise RuntimeError("设备已启动")
        self.episode_anchor = False
        self.phase = "STARTING"
        self.event("正在准备相机和遥测")
        try:
            if self.demo:
                if self.config.output_path() == (ROOT / "recording/vla_raw").resolve():
                    raise ValueError("演示数据请使用独立保存目录")
                from .demo import DemoSources
                sources = DemoSources()
                sources.start()
                self.telemetry = self.client = sources
                self.cameras = sources.cameras
            else:
                import fcntl
                calibration = self.config.calibration_path()
                lock_path = ROOT / "recording/ui/workstation.lock"
                lock_path.parent.mkdir(parents=True, exist_ok=True)
                self._station_lock = lock_path.open("a")
                try:
                    fcntl.flock(self._station_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as exc:
                    raise RuntimeError("另一工作台正在使用本机设备") from exc
                if not self.config.head_serial or not self.config.wrist_serial:
                    raise ValueError("请填写两路相机的实际序列号")
                if self.config.head_serial == self.config.wrist_serial:
                    raise ValueError("头部与腕部相机不能使用同一序列号")
                from sg100_teleop.camera.realsense_camera import RealSenseCamera
                from sg100_teleop.telemetry.teleop_telemetry import TeleopTelemetrySubscriber
                self.telemetry = TeleopTelemetrySubscriber("127.0.0.1:5560")
                self.cameras = {
                    "head": RealSenseCamera(role="head", serial=self.config.head_serial, expected_model="RealSense D455", enable_depth=False),
                    "right_wrist": RealSenseCamera(role="right_wrist", serial=self.config.wrist_serial, expected_model="RealSense D405", enable_depth=False),
                }
                self.telemetry.start()
                for camera in self.cameras.values():
                    camera.start()
            self.controller = EpisodeController(
                output_dir=self.config.output_path(), hz=30, language_instruction=self.config.instruction,
                telemetry=self.telemetry, head_camera=self.cameras["head"],
                wrist_camera=self.cameras["right_wrist"], camera_modalities=("rgb",))
            self.preview = PreviewHub(self.cameras)
            self.preview.start()
            if not self.demo:
                directory = ROOT / "recording/ui/sessions" / uuid.uuid4().hex
                directory.mkdir(parents=True, mode=0o700)
                self.client = ControlClient(directory)
                self.log_path = directory / "control.log"
                self.log_handle = self.log_path.open("w")
                command = [sys.executable, "-m", "sg100_teleop.web_ui.teleop_worker", "--channel", str(directory),
                           "--parent-pid", str(os.getpid()),
                           "--ip", self.config.avp_ip, "--calibration", str(calibration),
                           "--usdz", "sg100_teleop/assets/rm65_sg100/usdz/rm65_sg100_realworld_teleop_compat.usdz",
                           "--wrist-roll-ik", "--arm-backend", "real", "--arm-ip", self.config.arm_ip,
                           "--arm-safety-profile", "10", "--arm-tool-profile", "sg100_attached",
                           "--hand-backend", "real", "--hand-port", self.config.hand_port,
                           "--origin_position", str(self.config.origin_position).lower(),
                           "--telemetry-publish", "127.0.0.1:5560", "--telemetry-publish-hz", "100"]
                if self.station_lock:
                    command.append("--station-lock")
                if self.config.hand_sdk_dir:
                    command.extend(["--hand-sdk-dir", self.config.hand_sdk_dir])
                self.process = subprocess.Popen(command, cwd=ROOT, stdout=self.log_handle,
                                                stderr=subprocess.STDOUT, start_new_session=True)
                self.event("控制端正在连接；" + ("将执行当前 Biyi 回初始位流程" if self.config.origin_position else "跳过回初始位"))
            else:
                self.event("离线演示设备已就绪，未连接真机")
            self.phase = "RUNNING"
        except Exception:
            self._close_sources()
            self.phase = "ERROR"
            raise

    def takeover(self, action, body):
        # DemoSources has no hardware handles, sender, or model action queue.
        # Production needs a verified cross-process handoff before even start().
        if not self.demo:
            raise RuntimeError("原地接管被拒绝：无法核实推理控制权、动作队列及设备释放")
        with self.takeover_lock:
            if action == "takeover":
                if not body.get("scene_safe") is True:
                    raise RuntimeError("请先确认目标场景安全；未确认控制权交接")
                if self.controller is not None or self.takeover_stage != "idle":
                    raise RuntimeError("已有设备会话或控制权占用")
                try:
                    if self.demo_interlock is not None:
                        from sg100_teleop.control.station_authority import StationLease
                        state = json.loads((self.demo_interlock / "state.json").read_text())
                        if state.get("state") != "offered" or not isinstance(state.get("ticket"), str) or not state["ticket"]:
                            raise RuntimeError("缺少推理端交权凭据")
                        self.takeover_authority = StationLease(self.demo_interlock, "avp", ticket=state["ticket"])
                    self.start()  # demo=True creates only isolated in-memory sources
                    self.takeover_stage = "neutral"
                    self.takeover_feedback()
                except Exception:
                    self._close_sources()
                    self.phase = "STOPPED"
                    raise
                return
            if action == "takeover_enable" and self.takeover_stage == "neutral":
                instruction = str(body.get("instruction", "")).strip()
                if not instruction or len(instruction) > 2000 or body.get("scene_safe") is not True:
                    raise ValueError("请确认场景安全、中立姿态和有效任务指令")
                try:
                    self.takeover_feedback()
                    self.client.request("calibrate")
                    self.takeover_feedback(anchored=True)
                    self.controller.prepare_corrections(instruction)
                    self.client.request("recording_lock", active=True)
                    self.takeover_feedback(anchored=True)
                    self.client.request("arm")
                    self.takeover_stage = "correcting"
                except Exception:
                    self.cancel_takeover()
                    raise
                return
            if action == "takeover_step" and self.takeover_stage == "correcting":
                delta = body.get("delta")
                if type(delta) not in (float, int) or delta not in (-0.01, 0.01):
                    raise ValueError("无效模拟纠正")
                try:
                    state = self.takeover_feedback(anchored=True)
                    if not all(state.get(k) for k in ("arm_enabled", "hand_enabled", "recording_locked")):
                        raise RuntimeError("控制或录制未就绪")
                    self.client.capture_correction(self.controller, delta)
                except Exception:
                    self.cancel_takeover()
                    raise
                return
            raise RuntimeError("原地接管阶段无效")

    def takeover_feedback(self, *, anchored=False):
        if self.takeover_authority is not None:
            self.takeover_authority.check()
        state = self._require_ready_control()
        packet = self.telemetry.latest()
        if not packet or not state.get("tracking_valid") or state.get("estop_latched") is not False:
            raise RuntimeError("跟踪无效或设备急停")
        now = time.monotonic_ns()
        if (packet.get("controller_error") != 0 or packet.get("arm_status") != 0
                or not packet.get("arm_feedback_valid") or not packet.get("hand_feedback_valid")
                or any(not 0 <= now - packet.get(k, 0) <= 100_000_000
                       for k in ("arm_qpos_timestamp_ns", "hand_feedback_timestamp_ns"))
                or not all(camera.ready for camera in self.cameras.values())):
            raise RuntimeError("设备故障或反馈过期")
        if anchored and not state.get("avp_anchored"):
            raise RuntimeError("中立锚点无效")
        return state

    def cancel_takeover(self):
        try:
            self.client.request("disarm")
        finally:
            try:
                self.controller.abort_pending()
            finally:
                self._close_sources()
                self.phase = "STOPPED"

    def _require_ready_control(self):
        if self.client is None:
            raise RuntimeError("请先准备设备")
        state = self.client.snapshot()
        if self.process is not None and self.process.poll() is not None:
            raise RuntimeError("控制进程已退出，请查看诊断日志")
        if state.get("phase") != "READY" or not state.get("fresh"):
            raise RuntimeError("控制端尚未就绪或状态已过期")
        return state

    def control(self, command, **arguments):
        if command not in ("calibrate", "arm", "disarm", "mode", "script", "return_home"):
            raise ValueError("不支持的遥操操作")
        if command == "mode" and arguments.get("mode") not in MODES:
            raise ValueError("未知手部模式")
        if command == "script" and arguments.get("motion") not in ("close", "hold", "open"):
            raise ValueError("未知脚本动作")
        if command == "calibrate" and self.controller and self.controller.state is not EpisodeState.READY:
            raise RuntimeError("请先结束并处理当前数据，再建立锚点")
        if command == "return_home" and (self.controller is None or self.controller.state is not EpisodeState.READY):
            raise RuntimeError("请先保存或丢弃当前数据，再归位")
        if command == "disarm":
            # Stop bypasses readiness and the ordinary operation lock.
            self.stop_generation += 1
            try:
                result = self.client.request("disarm")
                self.event("已停止遥操")
                return result
            except (AttributeError, OSError, RuntimeError, ValueError) as exc:
                raise RuntimeError(f"停止未确认，请立即检查现场：{exc}") from exc
        self._require_ready_control()
        if command in ("calibrate", "return_home"):
            self.episode_anchor = False
        result = self.client.request(command, **arguments)
        if command == "calibrate":
            self.episode_anchor = True
        self.event({"calibrate": "锚点请求已提交，等待完成", "arm": "正在恢复手部 MODE7，等待臂手同步启用" if result.get("arming_pending") else "已启用遥操",
                    "mode": "手部模式已切换", "script": "脚本动作已设置",
                    "return_home": "正在归位；到位后请保持中立姿态，确认建立新锚点"}[command])
        return result

    def select_dagger_pose(self, filename, content):
        filename = str(filename or "").replace("\\", "/").rsplit("/", 1)[-1]
        if not filename.lower().endswith(".json") or len(filename) > 255:
            raise ValueError("只能选取 .json 格式的姿态文件")
        if not self.demo:
            raise RuntimeError("旧快照的 SG100 callback 手部角尚无经验证的 canonical 映射，拒绝定位")
        pose = DaggerPose.read(content)
        if self.controller is None or self.controller.state is not EpisodeState.READY:
            raise RuntimeError("请先准备设备，并保存或丢弃当前数据，再选取 DAgger 初始姿态")
        state = self._require_ready_control()
        if state.get("return_home", {}).get("stage") in ("MOVING", "ANCHORING"):
            raise RuntimeError("请等待当前归位或标定完成")
        identifier = uuid.uuid4().hex
        # Remember the filename before submitting: a lost receipt can still be
        # reconciled with the worker's operation ID in its next status update.
        self._dagger_pose = {"id": identifier, "filename": filename}
        self.client.request("dagger_pose", pose=pose.payload(), pose_id=identifier)
        self.event(f"已读取 {filename}，正在移动到 DAgger 初始姿态；到位后建立锚点并启用遥操")

    def stop_and_end(self):
        # Revoke first, even if a pending arm or recorder flush holds the lock.
        controller = self.controller
        self.control("disarm")
        with self.operation_lock:
            if controller is not None and controller is self.controller and controller.state is EpisodeState.RECORDING:
                time.sleep(self.settle_seconds)
                self.finish(stop_motion=False)

    def arm_and_record(self, instruction, generation):
        if generation != self.stop_generation:
            raise RuntimeError("已取消停止前的启用请求")
        if not self.controller or self.controller.state is not EpisodeState.READY or not self.episode_anchor:
            raise RuntimeError("本条请先按 C 建立锚点")
        if not instruction.strip() or len(instruction.strip()) > 2000:
            raise ValueError("请填写有效任务指令")
        status = self.snapshot()
        if not status["telemetry_alive"] or len(status["cameras"]) != 2 or not all(
                camera["ready"] for camera in status["cameras"].values()):
            raise RuntimeError("相机或遥测尚未就绪")
        if generation != self.stop_generation:
            return
        try:
            self.control("arm")
            # The enable receipt can precede publication of the new status file.
            deadline = time.monotonic() + 5
            while generation == self.stop_generation:
                state = self._require_ready_control()
                if state.get("arm_enabled") and state.get("hand_enabled"):
                    self.begin(instruction)
                    return
                if time.monotonic() >= deadline or state.get("estop_latched"):
                    raise RuntimeError(state.get("operator_error") or "启用遥操超时")
                time.sleep(0.03)
            # An overlapping D already revoked motion. Do not renew it on a late receipt.
            self.control("disarm")
        except Exception:
            self.control("disarm")
            raise

    def begin(self, instruction):
        if self.controller is None or self.controller.state is not EpisodeState.READY:
            raise RuntimeError("当前状态不能开始录制")
        if not self.episode_anchor:
            raise RuntimeError("本条请先按 C 建立锚点")
        state = self._require_ready_control()
        if not all(state.get(key) for key in ("tracking_valid", "avp_anchored", "arm_enabled", "hand_enabled")):
            raise RuntimeError("请先完成锚点、启用遥操并确认初始场景")
        instruction = str(instruction).strip()
        if not instruction or len(instruction) > 2000:
            raise ValueError("请填写有效任务指令")
        state = self.client.request("recording_lock", active=True)
        try:
            self.controller.language_instruction = instruction
            self.controller.turn_on()
            self.episode_anchor = False
        except Exception:
            self.client.request("recording_lock", active=False)
            raise
        pose_id = state.get("return_home", {}).get("dagger_pose_id")
        self._episode_dagger = bool(pose_id and pose_id != self._consumed_dagger_pose_id)
        if self._episode_dagger:
            self._consumed_dagger_pose_id = pose_id
        self.event("正在录制，任务指令已冻结")

    def finish(self, *, stop_motion=True):
        if self.controller is None or self.controller.state is not EpisodeState.RECORDING:
            raise RuntimeError("当前没有正在录制的片段")
        stop_error = None
        if stop_motion:
            self.event("正在停止遥操")
            try:
                self.control("disarm")
                self.event("已撤权，保留结束后的稳定画面")
                time.sleep(self.settle_seconds)
            except Exception as exc:
                stop_error = exc
        self.event("正在结束录制并检查数据")
        self.controller.turn_off()
        # Keep C locked until this candidate has been saved or discarded.
        self.event("数据检查完成，请回放并选择保存或丢弃")
        if stop_error:
            raise RuntimeError(f"录制已结束，但停止未确认：{stop_error}；请立即检查现场")

    def restart(self):
        if self.controller is None or self.controller.state is not EpisodeState.RECORDING:
            raise RuntimeError("当前没有正在录制的片段")
        state = self._require_ready_control()
        if state.get("arm_enabled") or state.get("hand_enabled") or state.get("arming_pending"):
            raise RuntimeError("请先停止遥操、复原场景并退出相机画面，再重录")
        if not state.get("tracking_valid") or not state.get("avp_anchored"):
            raise RuntimeError("跟踪或锚点已失效，不能直接 I 重录；请结束并丢弃本条，再 C → A → 开始录制")
        try:
            self.controller.restart_recording()
        except Exception:
            # A failed post-I start has already discarded the old attempt.
            # READY must not retain the old recording lock and trap C forever.
            if self.controller.state is EpisodeState.READY:
                self._episode_dagger = False
                self.client.request("recording_lock", active=False)
            raise
        self.event("旧的未保存片段已丢弃，新片段正在录制；failure_recovery 已标记")

    def confirm(self, decision, *, dagger=False):
        if self.controller is None:
            raise RuntimeError("设备未启动")
        if decision not in ("y", "n", "reset"):
            raise ValueError("未知保存操作")
        if decision == "y" and self.controller.validation_report and self.controller.validation_report.quality == "FAIL":
            raise RuntimeError("本条数据检查失败，请丢弃并重新采集")
        online = self.takeover_stage == "review"
        dagger = bool(dagger or self._episode_dagger or online)
        tags = (["failure_recovery"] if self.controller.failure_recovery else []) + (["dagger"] if dagger else [])
        instruction = self.controller.frozen_instruction
        if decision == "y" and self.demo:
            self.controller.candidate_arrays["capture_source"] = np.asarray("offline_demo")
            self.controller.candidate_arrays["dataset_status"] = np.asarray("OFFLINE_DEMO_NOT_TRAINING")
        source = "online_takeover" if online else "reconstructed_recovery" if self._episode_dagger else (
            "unknown" if self.controller.failure_recovery else "clean_demo"
        )
        if online and decision == "y":
            count = len(self.controller.candidate_arrays["timestamp_ns"])
            self.controller.candidate_arrays["human_correction_sequence"] = np.arange(1, count + 1, dtype=np.int64)
        result = self.controller.confirm(decision, is_dagger=bool(dagger), episode_source=source)
        self._episode_dagger = False
        if online:
            self.takeover_stage = "finished"
        try:
            self.client.request("recording_lock", active=False)
        finally:
            if result:
                self.saved_count += 1
                self.saved.appendleft({"id": result[0].stem, "path": str(result[0]), "demo": self.demo,
                                       "instruction": instruction, "tags": tags, "episode_source": source})
                self.event(f"已保存 {result[0].stem}")
            else:
                self.event("当前未保存片段已丢弃")

    def close(self):
        if self.controller is not None and self.controller.state is not EpisodeState.READY:
            raise RuntimeError("请先结束录制并保存或丢弃当前片段")
        if self.client is not None and (self.process is None or self.process.poll() is None):
            self.control("disarm")
            self.client.request("shutdown")
        if self.process is not None:
            try:
                self.process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                raise RuntimeError("控制端仍在清理资源；保留进程，请查看诊断窗口")
        self._close_sources()
        self.phase = "STOPPED"
        self.event("本轮设备已关闭")

    def _close_sources(self):
        if self.preview is not None:
            self.preview.close()
        for camera in self.cameras.values():
            try:
                camera.stop()
            except Exception:
                pass
        if self.telemetry is not None:
            self.telemetry.stop()
        if self.log_handle is not None:
            self.log_handle.close()
        if self._station_lock is not None:
            self._station_lock.close()
            self._station_lock = None
        if self.takeover_authority is not None:
            self.takeover_authority.close()
            self.takeover_authority = None
        self.takeover_stage = "idle"
        self.controller = self.telemetry = self.client = self.preview = self.log_handle = None
        self.cameras = {}
        self._fps = {}
        self.process = None
        self._dagger_pose = None
        self._consumed_dagger_pose_id = None
        self._episode_dagger = False

    def emergency_cleanup(self):
        """Server exit, not browser refresh: request disarm before any cleanup."""
        if self.client is not None:
            try:
                self.client.request("disarm", timeout=2)
                self.client.request("shutdown", timeout=2)
            except Exception as exc:
                print(f"[UI] stop unconfirmed: {exc}", file=sys.stderr)
        if self.controller is not None:
            try:
                self.controller.abort_pending()
            except Exception:
                pass
        if self.process is not None:
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("[UI] control process still cleaning up; not forcibly killed", file=sys.stderr)
        self._close_sources()

    def snapshot(self):
        now = time.monotonic_ns()
        # HTTP polling can overlap a completed save or a source shutdown.
        # Retain local references instead of re-reading fields after a guard.
        telemetry, client, process = self.telemetry, self.client, self.process
        controller = self.controller
        buffer = controller.buffer if controller else None
        writer = controller.media_writer if controller else None
        validation = controller.validation_report if controller else None
        cameras = {}
        problems = []
        for role, camera in self.cameras.items():
            frame = camera.latest_before(now)
            age = (now - frame.host_receive_monotonic_ns) / 1e6 if frame else None
            if frame:
                prior = self._fps.get(role)
                if prior is None:
                    self._fps[role] = (frame.frame_number, frame.host_receive_monotonic_ns, None)
                elif frame.host_receive_monotonic_ns - prior[1] >= 250_000_000:
                    self._fps[role] = (frame.frame_number, frame.host_receive_monotonic_ns,
                                       (frame.frame_number - prior[0]) * 1e9 / (frame.host_receive_monotonic_ns - prior[1]))
            cameras[role] = {"ready": bool(frame and age <= 100), "age_ms": age,
                             "frame": frame.frame_number if frame else None,
                             "fps": self._fps.get(role, (0, 0, None))[2],
                             "error": camera.last_error, "errors": camera.capture_error_count}
            if not cameras[role]["ready"]:
                problems.append(("头部" if role == "head" else "腕部") + "相机画面已过期或尚未到达")
        packet = telemetry.latest() if telemetry is not None else None
        if packet and packet.get("controller_error") not in (None, 0):
            problems.append(f"机械臂控制器错误：{packet['controller_error']}")
        control = client.snapshot() if client else {}
        if control.get("operator_error"):
            problems.append(control["operator_error"])
        home = control.get("return_home", {})
        message = self.message
        if (controller and controller.state is EpisodeState.READY
                and home.get("stage", "IDLE") != "IDLE" and not control.get("arm_enabled")):
            message = home.get("message") or message
        report = asdict(validation) if validation else None
        frames = len(buffer) if buffer is not None else 0
        return json_safe({
            "demo": self.demo, "phase": self.phase, "message": message,
            "problems": problems,
            "config": asdict(self.config), "cameras": cameras,
            "control": control,
            "control_exit_code": process.poll() if process else None,
            "episode_anchor": self.episode_anchor, "stop_generation": self.stop_generation,
            "telemetry_alive": bool(telemetry and telemetry.is_alive()),
            "recording_state": controller.state.value if controller else "STOPPED",
            "episode_index": controller.next_episode_index if controller else None,
            "instruction": controller.frozen_instruction if controller else None,
            "frames": frames, "duration_s": frames / 30,
            "failure_recovery": bool(controller and controller.failure_recovery),
            "takeover_stage": self.takeover_stage,
            "dagger": self._episode_dagger or self.takeover_stage == "review",
            "episode_source": "online_takeover" if self.takeover_stage in ("correcting", "review") else "reconstructed_recovery" if self._episode_dagger else (
                "unknown" if controller and controller.failure_recovery else "clean_demo"
            ) if controller else "unknown",
            "dagger_pose": self._dagger_pose if self._dagger_pose and home.get("dagger_pose_id") == self._dagger_pose["id"] else None,
            "dagger_pose_pending": bool(home.get("dagger_pose_id") and home["dagger_pose_id"] != self._consumed_dagger_pose_id),
            "writer_backlog": writer.backlog if writer else 0,
            "writer_errors": writer.error_count if writer else 0,
            "writer_drops": writer.drop_count if writer else 0,
            "quality": report, "training_ready": False,
            "disk_free_gb": round(shutil.disk_usage(ROOT).free / 1e9, 1),
            "saved": list(self.saved), "events": list(self.events),
            "saved_count": self.saved_count,
            "reference_updated_ns": self.reference_path.stat().st_mtime_ns if self.reference_path.exists() else None,
            "log_path": str(self.log_path) if self.log_path else None,
        })

    def media_path(self, episode, role, index):
        if role not in ("head", "right_wrist") or not 0 <= index <= 999999:
            raise ValueError("无效媒体索引")
        if episode == "pending":
            if self.controller is None or self.controller.state is not EpisodeState.PENDING_CONFIRMATION:
                raise FileNotFoundError("没有待确认数据")
            root = self.controller.pending_dir
            if root is None:
                raise FileNotFoundError("候选片段已处理")
        elif len(episode) == 14 and episode.startswith("episode_") and episode[8:].isdigit():
            root = self.config.output_path() / f"{episode}_media"
        else:
            raise ValueError("无效 episode")
        path = root / role / "rgb" / f"{index:06d}.jpg"
        if not path.is_file():
            raise FileNotFoundError("该帧不存在")
        return path

    @property
    def reference_path(self):
        return self.config_path.with_name(self.config_path.stem + "-head-reference.jpg")

    def capture_reference(self):
        if self.controller is None or self.controller.state is not EpisodeState.READY:
            raise RuntimeError("请在开始录制前设置参考画面")
        camera = self.cameras["head"]
        if not camera.ready:
            raise RuntimeError("头部相机画面已过期")
        import cv2
        frame = camera.latest_before(time.monotonic_ns())
        ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(frame.color_rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 97])
        if not ok:
            raise RuntimeError("参考图编码失败")
        self.reference_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.reference_path.with_suffix(".tmp")
        temporary.write_bytes(jpeg.tobytes())
        os.replace(temporary, self.reference_path)
        self.event("头部初始参考画面已保存，仅用于网页叠加")
