"""显式 On/I/Off/Y/N/Reset raw episode state machine。"""

from __future__ import annotations

from enum import Enum
import json
from pathlib import Path
import time
import uuid

import numpy as np

from sg100_teleop.data_collection.synchronized_sampler import SynchronizedSampler
from sg100_teleop.data_collection.vla_raw_buffer import VlaRawBuffer
from sg100_teleop.data_collection.vla_raw_schema import (
    DATASET_STATUS,
    DEFAULT_CAMERA_MODALITIES,
    DEFAULT_REQUIRED_CAMERAS,
    ROBOT_JOINT_NAMES,
    HAND_ACTION_DOMAIN,
    SCHEMA_NAME,
    SCHEMA_VERSION,
    TRAINING_READY,
    FreshnessThresholds,
    scan_next_episode_index,
    parse_camera_modalities,
    parse_required_cameras,
)
from sg100_teleop.data_collection.vla_raw_validator import (
    ValidationReport,
    telemetry_rate_diagnostics,
    validate_episode,
)
from sg100_teleop.data_collection.vla_raw_writer import (
    BoundedMediaWriter,
    discard_pending,
    save_episode_atomic,
)


class EpisodeState(str, Enum):
    READY = "READY"
    RECORDING = "RECORDING"
    PENDING_CONFIRMATION = "PENDING_CONFIRMATION"


class EpisodeController:
    def __init__(
        self,
        *,
        output_dir: str | Path,
        hz: float,
        language_instruction: str,
        telemetry,
        head_camera,
        wrist_camera,
        required_cameras: tuple[str, ...] = DEFAULT_REQUIRED_CAMERAS,
        camera_modalities: tuple[str, ...] = DEFAULT_CAMERA_MODALITIES,
        telemetry_required: bool = True,
        thresholds: FreshnessThresholds | None = None,
        writer_queue_size: int = 180,
    ) -> None:
        instruction = str(language_instruction).strip()
        if not instruction:
            raise ValueError("language instruction 不能为空")
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.hz = float(hz)
        if not np.isfinite(self.hz) or self.hz <= 0:
            raise ValueError("hz 必须 > 0")
        self.language_instruction = instruction
        self.telemetry = telemetry
        self.head_camera = head_camera
        self.wrist_camera = wrist_camera
        self.required_cameras = parse_required_cameras(required_cameras)
        self.camera_modalities = parse_camera_modalities(camera_modalities)
        self.telemetry_required = bool(telemetry_required)
        self.thresholds = thresholds or FreshnessThresholds()
        self.writer_queue_size = int(writer_queue_size)
        self.state = EpisodeState.READY
        self.next_episode_index = scan_next_episode_index(self.output_dir)
        self.frozen_instruction: str | None = None
        self.episode_start_monotonic_ns = 0
        self.episode_start_wall_ns = 0
        self.episode_stop_request_monotonic_ns = 0
        self.pending_dir: Path | None = None
        self.buffer: VlaRawBuffer | None = None
        self.media_writer: BoundedMediaWriter | None = None
        self.sampler: SynchronizedSampler | None = None
        self.candidate_arrays: dict[str, np.ndarray] | None = None
        self.validation_report: ValidationReport | None = None
        self._telemetry_stats_start: dict[str, int] = {}
        self._robot_telemetry_present = False
        self.failure_recovery = False

    def turn_on(self) -> int:
        return self._start_recording(instruction=self.language_instruction)

    def prepare_corrections(self, instruction: str) -> int:
        """Allocate the writer without sampling startup or waiting frames."""
        return self._start_recording(instruction=instruction, event_driven=True)

    def _start_recording(
        self, *, instruction: str, discard_before_monotonic_ns: int = 0, event_driven: bool = False
    ) -> int:
        if self.state is not EpisodeState.READY:
            raise RuntimeError(f"On 仅在 READY 可用，当前 {self.state.value}")
        if not self.head_camera.ready:
            raise RuntimeError("HEAD D455 stream 未 READY")
        self._require_fresh_camera(self.head_camera, "HEAD D455")
        if (
            "right_wrist" in self.required_cameras
            and (self.wrist_camera is None or not self.wrist_camera.ready)
        ):
            raise RuntimeError("WRIST D405 stream 未 READY")
        if "right_wrist" in self.required_cameras:
            self._require_fresh_camera(self.wrist_camera, "WRIST D405")
        self._robot_telemetry_present = bool(self.telemetry.is_alive())
        if self.telemetry_required and not self._robot_telemetry_present:
            raise RuntimeError("Robot telemetry publisher 未 READY或已 stale")
        self.failure_recovery = False
        self.frozen_instruction = str(instruction)
        self.buffer = VlaRawBuffer()
        self.pending_dir = self.output_dir / f".pending_{uuid.uuid4().hex}"
        self.episode_start_monotonic_ns = time.monotonic_ns()
        self.episode_start_wall_ns = time.time_ns()
        self.episode_stop_request_monotonic_ns = 0
        self.candidate_arrays = None
        self.validation_report = None
        self._telemetry_stats_start = dict(self.telemetry.stats)
        try:
            self.media_writer = BoundedMediaWriter(
                self.pending_dir,
                camera_roles=self.required_cameras,
                camera_modalities=self.camera_modalities,
                queue_size=self.writer_queue_size,
            )
            self.sampler = SynchronizedSampler(
                hz=self.hz,
                start_monotonic_ns=self.episode_start_monotonic_ns,
                telemetry=self.telemetry,
                head_camera=self.head_camera,
                wrist_camera=self.wrist_camera,
                camera_roles=self.required_cameras,
                camera_modalities=self.camera_modalities,
                buffer=self.buffer,
                media_writer=self.media_writer,
                thresholds=self.thresholds,
                discard_before_monotonic_ns=discard_before_monotonic_ns,
            )
            # Materialize tick 0 before returning RECORDING so even an
            # immediate operator Off has one row. On 边界语义下 tick 0 的
            # source 只能是 pre-On 的，会以 invalid 诚实记录（见
            # _age_and_valid 的 floor 检查），不作为正式 sample。
            if not event_driven:
                self.sampler.sample_tick(0, self.episode_start_monotonic_ns, time.monotonic_ns())
                self.sampler.start(start_index=1)
        except Exception:
            if self.media_writer is not None:
                self.media_writer.close()
            if self.pending_dir is not None:
                self._discard_current_pending()
            self._clear_candidate_state()
            raise
        self.state = EpisodeState.RECORDING
        return self.next_episode_index

    def _require_fresh_camera(self, camera, name: str) -> None:
        now = time.monotonic_ns()
        frame = camera.latest_before(now)
        if frame is None or not 0 <= now - frame.host_receive_monotonic_ns <= self.thresholds.max_camera_age_ns:
            raise RuntimeError(f"{name} 画面已过期，不能开始录制")

    def restart_recording(self) -> int:
        """Discard only this unsaved attempt, then reuse the On recording path.

        Stop the sampler and drain/close its writer before deleting its private
        staging directory. Sources stay warm; stale source frames must not be
        copied into the new recording. A failed restart never restores the
        discarded attempt or silently enables robot motion.
        """
        if self.state is not EpisodeState.RECORDING:
            raise RuntimeError("I 仅在 RECORDING 可用")
        self._check_pending_directory()
        assert self.frozen_instruction is not None
        instruction = self.frozen_instruction
        requested_ns = time.monotonic_ns()
        self.abort_pending()
        self._wait_for_restart_frames(requested_ns)
        index = self._start_recording(
            instruction=instruction, discard_before_monotonic_ns=requested_ns
        )
        self.failure_recovery = True
        return index

    def _wait_for_restart_frames(self, requested_ns: int) -> None:
        """Wait at most 2 s for post-I frames, without restarting live sources.

        On creates tick 0 immediately and requires one media set per row. Wait
        before starting its new timeline rather than copying pre-I frames,
        fabricating placeholder images, or saving an incomplete media timeline.
        """
        cameras = [("HEAD D455", self.head_camera)]
        if "right_wrist" in self.required_cameras:
            cameras.append(("WRIST D405", self.wrist_camera))
        deadline_ns = time.monotonic_ns() + 2_000_000_000
        while True:
            now_ns = time.monotonic_ns()
            fresh = True
            for name, camera in cameras:
                if camera is None or not camera.ready:
                    raise RuntimeError(f"{name} stream 未 READY，无法重录")
                frame = camera.latest_before(now_ns)
                if frame is None or frame.host_receive_monotonic_ns < requested_ns:
                    fresh = False
                elif "depth" in self.camera_modalities and (
                    frame.depth_uint16 is None
                    or SynchronizedSampler._depth_source(frame)[0] < requested_ns
                ):
                    fresh = False
            if fresh:
                return
            if now_ns >= deadline_ns:
                raise RuntimeError("重录等待按 I 之后的新相机帧超时（2 秒）")
            time.sleep(0.005)

    def _check_pending_directory(self) -> Path:
        pending = self.pending_dir
        if (
            pending is None
            or pending.parent.resolve() != self.output_dir.resolve()
            or not pending.name.startswith(".pending_")
            or pending.is_symlink()
        ):
            raise RuntimeError("拒绝删除：当前路径不是 Recorder 自己的暂存目录")
        return pending

    def _discard_current_pending(self) -> None:
        discard_pending(self._check_pending_directory())

    @staticmethod
    def _camera_metadata(
        prefix: str, camera, *, present: bool, depth_present: bool
    ) -> dict[str, np.ndarray]:
        if not present:
            return {
                f"{prefix}_camera_present": np.asarray(False, dtype=bool),
                f"{prefix}_depth_present": np.asarray(False, dtype=bool),
                f"{prefix}_camera_model": np.asarray(""),
                f"{prefix}_camera_serial": np.asarray(""),
                f"{prefix}_camera_width": np.asarray(0, dtype=np.int32),
                f"{prefix}_camera_height": np.asarray(0, dtype=np.int32),
                f"{prefix}_camera_fps": np.asarray(0, dtype=np.int32),
                f"{prefix}_depth_scale": np.asarray(np.nan, dtype=np.float64),
                f"{prefix}_color_intrinsics": np.full((3, 3), np.nan),
                f"{prefix}_depth_intrinsics": np.full((3, 3), np.nan),
                f"{prefix}_color_format": np.asarray(""),
                f"{prefix}_depth_format": np.asarray(""),
                f"{prefix}_color_stream_profile": np.asarray(""),
                f"{prefix}_depth_stream_profile": np.asarray(""),
                f"{prefix}_depth_aligned_to": np.asarray(""),
                f"{prefix}_extrinsics_to_robot": np.asarray(
                    "UNAVAILABLE / NOT_CALIBRATED"
                ),
            }
        metadata = camera.metadata()
        return {
            f"{prefix}_camera_present": np.asarray(True, dtype=bool),
            f"{prefix}_depth_present": np.asarray(depth_present, dtype=bool),
            f"{prefix}_camera_model": np.asarray(str(metadata["model"])),
            f"{prefix}_camera_serial": np.asarray(str(metadata["serial"])),
            f"{prefix}_camera_width": np.asarray(int(metadata["width"]), dtype=np.int32),
            f"{prefix}_camera_height": np.asarray(int(metadata["height"]), dtype=np.int32),
            f"{prefix}_camera_fps": np.asarray(int(metadata["fps"]), dtype=np.int32),
            f"{prefix}_depth_scale": np.asarray(
                float(metadata.get("depth_scale", np.nan))
                if depth_present else np.nan,
                dtype=np.float64,
            ),
            f"{prefix}_color_intrinsics": np.asarray(metadata["color_intrinsics"], dtype=np.float64),
            f"{prefix}_depth_intrinsics": (
                np.asarray(metadata.get("depth_intrinsics"), dtype=np.float64)
                if depth_present else np.full((3, 3), np.nan)
            ),
            f"{prefix}_color_format": np.asarray(str(metadata.get("color_format", "RGB8"))),
            f"{prefix}_depth_format": np.asarray(
                str(metadata.get("depth_format", "Z16_UINT16"))
                if depth_present else ""
            ),
            f"{prefix}_color_stream_profile": np.asarray(str(metadata.get("color_stream_profile", ""))),
            f"{prefix}_depth_stream_profile": np.asarray(
                str(metadata.get("depth_stream_profile", ""))
                if depth_present else ""
            ),
            f"{prefix}_depth_aligned_to": np.asarray(
                str(metadata.get("depth_aligned_to", "color"))
                if depth_present else "DISABLED"
            ),
            f"{prefix}_extrinsics_to_robot": np.asarray(str(metadata.get(
                "extrinsics_to_robot", "UNAVAILABLE / NOT_CALIBRATED"
            ))),
        }

    def turn_off(self) -> ValidationReport:
        if self.state is not EpisodeState.RECORDING:
            raise RuntimeError(f"Off 仅在 RECORDING 可用，当前 {self.state.value}")
        # Stop request timestamp is captured before stopping; no new tick may
        # be created once sampler.stop() returns.
        self.episode_stop_request_monotonic_ns = time.monotonic_ns()
        assert self.sampler is not None and self.media_writer is not None
        assert self.buffer is not None and self.pending_dir is not None
        self.sampler.stop()
        self.media_writer.close()
        arrays = self.buffer.arrays()
        arrays.update({
            "schema_name": np.asarray(SCHEMA_NAME),
            "schema_version": np.asarray(SCHEMA_VERSION, dtype=np.int32),
            "episode_index": np.asarray(self.next_episode_index, dtype=np.int64),
            "language_instruction": np.asarray(self.frozen_instruction),
            "dataset_hz": np.asarray(self.hz, dtype=np.float64),
            "episode_start_monotonic_ns": np.asarray(self.episode_start_monotonic_ns, dtype=np.int64),
            "episode_start_wall_ns": np.asarray(self.episode_start_wall_ns, dtype=np.int64),
            "episode_stop_request_monotonic_ns": np.asarray(
                self.episode_stop_request_monotonic_ns, dtype=np.int64
            ),
            "robot_joint_names": np.asarray(ROBOT_JOINT_NAMES),
            "robot_desired_qcmd_semantics": np.asarray(
                "AVP/policy desired absolute joint position command before "
                "backend safety limiting"
            ),
            "robot_effective_qcmd_semantics": np.asarray(
                "final accepted backend command after safety/limiting/allowlist; "
                "SG100 hand uses SDK user-angle radians"
            ),
            "robot_qcmd_hand_domain": np.asarray(HAND_ACTION_DOMAIN),
            "robot_qpos_semantics": np.asarray(
                "measured robot joint state feedback; never inferred from "
                "desired command"
            ),
            "dataset_status": np.asarray(DATASET_STATUS),
            "training_ready": np.asarray(TRAINING_READY, dtype=bool),
            "hardware_execution": np.asarray(False, dtype=bool),
            "robot_telemetry_present": np.asarray(
                self._robot_telemetry_present, dtype=bool
            ),
            "required_cameras": np.asarray(self.required_cameras),
            "camera_modalities": np.asarray(",".join(self.camera_modalities)),
            "record_depth": np.asarray(
                "depth" in self.camera_modalities, dtype=bool
            ),
            "camera_configuration_mode": np.asarray(
                "DUAL_PRODUCTION"
                if "right_wrist" in self.required_cameras
                else "HEAD_ONLY_BRINGUP"
            ),
            "dual_camera_synchronization": np.asarray(
                "HOST MONOTONIC SOFTWARE ALIGNMENT"
                if "right_wrist" in self.required_cameras
                else "NOT_APPLICABLE_HEAD_ONLY"
            ),
            "camera_device_clock_domains_shared": np.asarray(False, dtype=bool),
            "sg100_feedback_map_status": np.asarray("F_FB_PENDING"),
            "media_writer_max_backlog": np.asarray(
                self.media_writer.max_backlog, dtype=np.int64
            ),
            "media_writer_drop_count": np.asarray(
                self.media_writer.drop_count, dtype=np.int64
            ),
            "media_writer_error_count": np.asarray(
                self.media_writer.error_count, dtype=np.int64
            ),
        })
        arrays.update(self.thresholds.as_metadata())
        arrays.update(self._camera_metadata(
            "head", self.head_camera, present=True,
            depth_present="depth" in self.camera_modalities,
        ))
        arrays.update(self._camera_metadata(
            "wrist",
            self.wrist_camera,
            present="right_wrist" in self.required_cameras,
            depth_present=(
                "right_wrist" in self.required_cameras
                and "depth" in self.camera_modalities
            ),
        ))
        stats = self.telemetry.stats
        episode_received = max(
            0,
            int(stats["received_packets"])
            - int(self._telemetry_stats_start.get("received_packets", 0)),
        )
        episode_gaps = max(
            0,
            int(stats["sequence_gap_count"])
            - int(self._telemetry_stats_start.get("sequence_gap_count", 0)),
        )
        arrays["telemetry_received_packets"] = np.asarray(
            episode_received, dtype=np.int64
        )
        arrays["telemetry_sequence_gap_count"] = np.asarray(
            episode_gaps, dtype=np.int64
        )
        arrays["telemetry_publish_hz_requested"] = np.asarray(
            self.sampler.telemetry_publish_hz_requested, dtype=np.float64
        )
        rate_diagnostics = telemetry_rate_diagnostics(arrays)
        arrays["telemetry_publish_hz_effective"] = np.asarray(
            rate_diagnostics["telemetry_effective_hz"], dtype=np.float64
        )
        report = validate_episode(
            arrays,
            media_root=self.pending_dir,
            writer_drop_count=self.media_writer.drop_count,
            writer_error_count=self.media_writer.error_count,
            telemetry_sequence_gap_count=episode_gaps,
            enabled_camera_roles=self.required_cameras,
            enabled_camera_modalities=self.camera_modalities,
        )
        arrays["validation_quality"] = np.asarray(report.quality)
        self.candidate_arrays = arrays
        self.validation_report = report
        self.state = EpisodeState.PENDING_CONFIRMATION
        return report

    def confirm(
        self, decision: str, *, is_dagger: bool = False, episode_source: str = "unknown"
    ) -> tuple[Path, Path] | None:
        if self.state is not EpisodeState.PENDING_CONFIRMATION:
            raise RuntimeError("Y/N/Reset 仅在 PENDING_CONFIRMATION 可用")
        choice = str(decision).strip().lower()
        if choice == "y":
            assert self.candidate_arrays is not None and self.pending_dir is not None
            # Independent episode annotations; never change RAW arrays or validity.
            tags = []
            if self.failure_recovery:
                tags.append("failure_recovery")
            if is_dagger:
                tags.append("dagger")
            metadata_path = self.pending_dir / "metadata.json"
            if episode_source not in {"unknown", "clean_demo", "reconstructed_recovery", "online_takeover"}:
                raise ValueError("未知的采集来源")
            if tags or episode_source != "unknown":
                metadata_path.write_text(
                    json.dumps({"episode_tags": tags, **({"episode_source": episode_source} if episode_source != "unknown" else {})}, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            elif metadata_path.exists():
                # A failed save may be retried with a different DAgger answer.
                metadata_path.unlink()
            saved = save_episode_atomic(
                self.output_dir,
                self.next_episode_index,
                self.candidate_arrays,
                self.pending_dir,
            )
            self.next_episode_index += 1
            self._clear_candidate_state()
            self.state = EpisodeState.READY
            return saved
        if choice in ("n", "reset"):
            assert self.pending_dir is not None
            self._discard_current_pending()
            if choice == "reset":
                self.telemetry.clear()
                self.head_camera.clear()
                if self.wrist_camera is not None:
                    self.wrist_camera.clear()
            self._clear_candidate_state()
            self.state = EpisodeState.READY
            return None
        raise ValueError("PENDING_CONFIRMATION 只接受 Y、N 或 Reset")

    def handle_input(self, command: str, *, is_dagger: bool = False):
        value = str(command).strip().lower()
        if self.state is EpisodeState.READY:
            if value == "on":
                return self.turn_on()
            return None
        if self.state is EpisodeState.RECORDING:
            if value == "off":
                return self.turn_off()
            if value == "i":
                return self.restart_recording()
            return None
        if value in ("y", "n", "reset"):
            return self.confirm(value, is_dagger=is_dagger)
        return None

    def abort_pending(self) -> None:
        if self.sampler is not None:
            self.sampler.stop()
        if self.media_writer is not None:
            self.media_writer.close()
        if self.pending_dir is not None:
            self._discard_current_pending()
        self._clear_candidate_state()
        self.state = EpisodeState.READY

    def _clear_candidate_state(self) -> None:
        self.frozen_instruction = None
        self.episode_start_monotonic_ns = 0
        self.episode_start_wall_ns = 0
        self.episode_stop_request_monotonic_ns = 0
        self.pending_dir = None
        self.buffer = None
        self.media_writer = None
        self.sampler = None
        self.candidate_arrays = None
        self.validation_report = None
        self.failure_recovery = False
        self._telemetry_stats_start = {}
        self._robot_telemetry_present = False
