"""Run the G7 SDK's personal hand calibration, independently of robot control.

This writes an SDK hand-profile BIN, not a HandCalibration normalization YAML.
The SDK owns gesture capture; no external update/poll loop runs during calibration.
"""

from __future__ import annotations

import argparse
import ctypes as ct
import os
from pathlib import Path
import queue
import signal
import sys
import threading

from sg100_teleop.tracking.g7_source import (
    HhSdkCalibCallback, HhSdkConfig, disable_sdk_pinch, load_g7_library,
)
from sg100_teleop.tracking.hand_source import add_g7_arguments


GESTURES = {
    1: ("平放张开", "手掌贴紧水平桌面，四指伸直并尽量并拢，手背朝上，拇指自然放松。"),
    2: ("握拳静止", "保持握拳姿态并静止。"),
    3: ("反复握拳", "持续交替握拳与张开，四指尽量并拢，拇指自然放松。"),
    4: ("拇指活动", "反复屈伸大拇指。"),
    5: ("食指对指", "拇指与食指指尖相对，不要压紧指腹。"),
    6: ("中指对指", "拇指与中指指尖相对，不要压紧指腹。"),
    7: ("无名指对指", "拇指与无名指指尖相对，不要压紧指腹。"),
    8: ("小指对指", "拇指与小指指尖相对，不要压紧指腹。"),
}
DETAILS = {
    1: "样本太少", 2: "线圈或惯性信号不足", 3: "本段要求静止，但检测到移动",
    4: "本段要求活动，但动作幅度不足", 5: "姿势不符合要求",
}
ERRORS = {
    1: "HH_SDK_ERR_ARG：参数无效",
    2: "HH_SDK_ERR_IO：采集中断或动作重采仍不合格",
    3: "HH_SDK_ERR_NOT_READY：数据未就绪；对指标定需要先完成普通标定",
    4: "HH_SDK_ERR_SOLVE：标定计算失败",
    5: "HH_SDK_ERR_INTERNAL：SDK 内部错误",
    6: "HH_SDK_ERR_CANCELLED：标定已取消",
    7: "HH_SDK_NO_DATA：没有新样本",
    8: "HH_SDK_ERR_OVERFLOW：采集缓冲溢出",
    9: "HH_SDK_ERR_OFFLINE：手套离线",
}
MODE_NAMES = {"general": "普通手型标定", "pinch": "对指标定"}


class CalibrationCancelled(RuntimeError):
    pass


def format_calibration_event(event):
    title, instruction = GESTURES.get(event.gesture, (f"手势 {event.gesture}", ""))
    prefix = f"[{event.step}/{event.step_count}] {title}"
    if event.phase == 1:
        return f"{prefix}：{instruction} 准备倒计时 {event.seconds_left} 秒。"
    if event.phase == 2:
        progress = f"剩余 {event.seconds_left} 秒" if event.seconds_left > 0 else "保持不动，等待采够有效帧"
        return f"{prefix}：采集中，{progress}。"
    if event.phase == 3:
        reason = DETAILS.get(event.detail, f"原因码 {event.detail}")
        return f"{prefix}：{reason}，SDK 将重录本段（最多采集 3 次）。"
    if event.phase == 4:
        return "正在计算个人手型，可能需要几分钟；Ctrl+C 可取消。"
    if event.phase == 5:
        return "SDK 已完成本阶段并写入个人手型。"
    return f"SDK 标定事件：phase={event.phase}, gesture={event.gesture}, detail={event.detail}"


class G7CalibrationJob:
    """One owner thread for create/configure/calibrate/destroy; cancel is SDK-safe.

    Callbacks only copy progress into a queue and check cancellation. The main
    thread displays it and can cancel a long native solve through calib_cancel.
    """

    def __init__(self, args):
        self.args = args
        self.messages = queue.SimpleQueue()
        self.done = threading.Event()
        self.error = None
        self.completed_modes = []
        self._cancel = threading.Event()
        self._handle_lock = threading.Lock()
        self._handle = None
        self._lib = None
        self._thread = threading.Thread(target=self._run, name="g7-calibration")

    def start(self):
        self._thread.start()

    def join(self):
        self._thread.join()

    def cancel(self):
        self._cancel.set()
        # Serialize cancellation with handle publication/removal to avoid use
        # after destroy. This is the only SDK call allowed off the owner thread.
        with self._handle_lock:
            if self._handle is not None:
                result = self._lib.hh_sdk_calib_cancel(self._handle)
                if result != 0:
                    self.messages.put(f"SDK 取消请求返回 code={result}；回调也将请求取消。")

    def _check_cancelled(self):
        if self._cancel.is_set():
            raise CalibrationCancelled("标定已取消。已成功保存的阶段仍保留。")

    def _calibrate(self, lib, handle, mode):
        self._check_cancelled()
        last_event = None
        last_detail = 0
        callback_error = None

        def on_event(pointer, _user):
            nonlocal last_event, last_detail, callback_error
            if self._cancel.is_set():
                return 1
            try:
                event = pointer.contents
                identity = tuple(getattr(event, name) for name, _ in event._fields_)
                last_detail = event.detail
                if identity != last_event:
                    self.messages.put(f"{MODE_NAMES[mode]}：{format_calibration_event(event)}")
                    last_event = identity
            except Exception as exc:
                # Python exceptions must not escape a ctypes callback.
                callback_error = exc
                return 1
            return int(self._cancel.is_set())

        # Keep the CFUNCTYPE object alive until the blocking native call returns.
        callback = HhSdkCalibCallback(on_event)
        function = getattr(lib, f"hh_sdk_calib_{mode}")
        result = function(handle, callback, None)
        if callback_error is not None:
            raise RuntimeError(f"G7 标定进度回调失败：{callback_error}") from callback_error
        if result == 6:
            raise CalibrationCancelled("SDK 已取消本阶段标定。已成功保存的阶段仍保留。")
        if result != 0:
            detail = f"；最后重采原因：{DETAILS[last_detail]}" if last_detail in DETAILS else ""
            raise RuntimeError(
                f"{MODE_NAMES[mode]}失败：code={result} "
                f"({ERRORS.get(result, '未知 SDK 错误')}){detail}"
            )
        profile = Path(self.args.glove_profile).expanduser().resolve()
        if not profile.is_file() or profile.stat().st_size == 0:
            raise RuntimeError(f"SDK 返回成功，但个人手型文件不存在或为空：{profile}")
        self.completed_modes.append(mode)
        self.messages.put(f"{MODE_NAMES[mode]}成功，已保存：{profile}")
        # The SDK documents that this setting survives calibration; verify it
        # before another stage and keep the same setting as G7 teleoperation.
        disable_sdk_pinch(lib, handle)
        self._check_cancelled()

    def _run(self):
        handle = None
        try:
            self._check_cancelled()
            lib = load_g7_library(self.args.glove_sdk_dir)
            profile = Path(self.args.glove_profile).expanduser().resolve()
            profile.parent.mkdir(parents=True, exist_ok=True)
            cfg = HhSdkConfig()
            cfg.struct_size = ct.sizeof(cfg)
            cfg.serial_port = os.fsencode(self.args.glove_port)
            cfg.baud = self.args.glove_baudrate
            cfg.hand = 0  # Read board identity; do not relabel a left glove.
            cfg.profile_path = os.fsencode(profile)
            cfg.cache_dir = os.fsencode(Path(self.args.glove_cache_dir).expanduser().resolve()) if self.args.glove_cache_dir else None
            self.messages.put(f"正在连接 G7：{self.args.glove_port}")
            handle = lib.hh_sdk_create(ct.byref(cfg))
            if not handle:
                raise ConnectionError(f"G7 创建失败：{self.args.glove_port}；请检查串口并退出占用手套的其他程序。")
            with self._handle_lock:
                self._lib, self._handle = lib, handle
            self._check_cancelled()
            if lib.hh_sdk_hand(handle) != 2:
                raise ValueError("本入口用于 SG100 右手，请连接右手 G7 手套。")
            disable_sdk_pinch(lib, handle)
            self.messages.put("右手 G7 已连接，SDK 捏合优化已关闭。请按下面的手势提示操作。")
            modes = ("general", "pinch") if self.args.mode == "both" else (self.args.mode,)
            for mode in modes:
                self._calibrate(lib, handle, mode)
        except Exception as exc:
            self.error = exc
        finally:
            # Pending cancel calls finish before removal; future calls cannot
            # reach this handle. Destruction remains on its owner thread.
            with self._handle_lock:
                self._handle = None
            try:
                if handle:
                    lib.hh_sdk_destroy(handle)
            except Exception as exc:
                if self.error is None:
                    self.error = exc
            finally:
                self.done.set()


def build_parser():
    parser = argparse.ArgumentParser(description="调用 G7 SDK 标定右手个人手型，保存 BIN（独立于机器人和归一化 YAML）。")
    add_g7_arguments(parser, require_port=True, require_profile=True)
    parser.add_argument("--mode", choices=("general", "pinch", "both"), default="general",
                        help="general 普通标定（默认）；pinch 对指标定；both 依次执行两者")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.glove_baudrate <= 0:
        parser.error("--glove-baudrate 必须大于 0")
    profile = args.glove_profile.expanduser().resolve()
    if profile.exists() and not profile.is_file():
        parser.error("--glove-profile 必须是个人手型文件路径，不能是目录")
    if args.mode == "pinch" and (not profile.is_file() or profile.stat().st_size == 0):
        parser.error("对指标定需要已有普通标定手型；请先执行 --mode general 或 --mode both")

    print("G7 SDK 个人手型标定：仅连接手套，按提示采集，Ctrl+C 取消。", flush=True)
    print(f"手型文件：{profile}（成功阶段由 SDK 写入或更新）", flush=True)
    print("本命令生成 BIN；人手特征归一化 YAML 仍需单独标定。", flush=True)
    cancellation_requested = False

    def request_cancel(_signum, _frame):
        nonlocal cancellation_requested
        cancellation_requested = True

    old_handlers = {}
    job = G7CalibrationJob(args)
    started = False

    def drain_messages():
        while True:
            try:
                message = job.messages.get_nowait()
            except queue.Empty:
                return
            print(message, flush=True)

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            old_handlers[signum] = signal.signal(signum, request_cancel)
        job.start()
        started = True
        cancel_sent = False
        while not job.done.wait(0.1):
            drain_messages()
            if cancellation_requested and not cancel_sent:
                print("正在请求 SDK 取消，等待释放手套串口……", flush=True)
                job.cancel()
                cancel_sent = True
        drain_messages()
    finally:
        try:
            # Also release the native handle if terminal output fails or the
            # foreground loop raises. Only the owner worker may destroy it.
            if started:
                if not job.done.is_set():
                    job.cancel()
                    while not job.done.wait(0.1):
                        pass
                job.join()
        finally:
            for signum, old_handler in old_handlers.items():
                signal.signal(signum, old_handler)
    if job.error is not None:
        print(str(job.error), file=sys.stderr, flush=True)
        return 130 if isinstance(job.error, CalibrationCancelled) else 1
    print("标定完成。遥操作时请用 --glove-profile 指定上面的同一个 BIN 文件。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
