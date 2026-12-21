"""Calibrate the right Touch position against RM65 base axes using Unity only."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

from sg100_teleop.calibration.vr_calibration import (
    ConsoleKeyReader, GuidedPositionCalibrator, default_calibration_path,
    save_calibration_atomic,
)
from sg100_teleop.tracking.arm_hand_sources import describe_inputs
from sg100_teleop.tracking.meta_source import META_TCP_PORT, MetaWristSource


def run_calibration(source, keys, output: Path) -> bool:
    """Collect new, unclutched coordinates only after each Enter press."""
    guide = GuidedPositionCalibrator()
    print(f"标定文件  {output}")
    print("仅采集 Unity 右手柄位置，无需按手柄 B。按 R 重做，Esc 取消。")
    print(guide.start().message, flush=True)
    sequence = 0
    last_status = None
    while True:
        sample = source.get_latest()
        if sample is None:
            status = source.no_sample_reason
            if status in ("TCP_DISCONNECTED", "TCP_RECORD_TOO_LONG"):
                raise ConnectionError(f"Unity 连接已中断（{status}），请重新进入 Play 后再标定。")
        elif time.monotonic_ns() - sample.received_monotonic_ns > 500_000_000:
            status = "STALE"
        elif sample.raw_position is None:
            status = sample.reason or "INVALID_RECORD"
        else:
            status = "OK"

        # A single TCP read may contain a lost-tracking record followed by a
        # good one. Never mix points collected across that interruption.
        interrupted = source.last_invalid_sequence > sequence
        if last_status == "OK" and (status != "OK" or interrupted):
            print("跟踪中断，已清除本轮样本。", guide.redo().message, flush=True)
        if last_status != status:
            print("[TRACKING]", describe_inputs({"Meta": status}), flush=True)
            last_status = status

        if sample is not None and sample.sequence != sequence:
            sequence = sample.sequence
            if status == "OK" and guide.capture_requested:
                update = guide.observe(sample.raw_position)
                if update is not None:
                    print(update.message, flush=True)

        for key in keys.poll():
            if key == "\x1b":
                print(guide.cancel().message)
                return False
            if key.lower() == "r":
                print(guide.redo().message, flush=True)
            elif key in ("\r", "\n"):
                if status == "OK":
                    print(guide.request_capture().message, flush=True)
                else:
                    print("请等到 Meta=OK 再按 Enter。", flush=True)
            elif key.lower() == "y" and guide.awaiting_confirmation:
                save_calibration_atomic(output, guide.pending_result)
                guide.finish()
                print(f"标定已保存到 {output}。")
                if output.resolve() == default_calibration_path().resolve():
                    print("下次启动 Meta 遥操作时自动加载。")
                else:
                    print(f'启动 Meta 遥操作时加上 --meta-calibration "{output.resolve()}"。')
                return True
        if not keys.available:
            raise RuntimeError("无法读取键盘，请在交互式 PowerShell 终端中运行。")
        time.sleep(0.002)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Meta 右手柄 → RM65 基坐标 XYZ 标定（仅连接 Unity）")
    parser.add_argument("--meta-ip", default="127.0.0.1", help="Unity TCP 主机")
    parser.add_argument("--meta-port", type=int, default=META_TCP_PORT, help="Unity TCP 端口")
    parser.add_argument("--output", type=Path, default=default_calibration_path(),
                        help="保存的 JSON 路径，默认使用 Meta 遥操作的标定文件")
    args = parser.parse_args(argv)
    if not args.meta_ip.strip() or not 1 <= args.meta_port <= 65535:
        parser.error("请检查 Unity 地址和端口。")
    keys = ConsoleKeyReader()
    if not keys.available:
        parser.error("请在 Windows PowerShell 终端中运行标定。")
    source = MetaWristSource(args.meta_ip, args.meta_port, connection_timeout=5.0)
    try:
        source.start()
        run_calibration(source, keys, args.output)
    except KeyboardInterrupt:
        print("已取消标定。")
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"标定失败，{exc}\n")
    finally:
        source.close()


if __name__ == "__main__":
    main()
