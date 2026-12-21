"""Optional tracking inputs sharing the existing AVP hand feature contract."""

from dataclasses import dataclass
import os
from pathlib import Path
import sys

import numpy as np


@dataclass(frozen=True)
class HandInputSample:
    hand: np.ndarray | None
    sequence: object
    received_monotonic_ns: int
    valid: bool = True
    reason: str = ""


def add_hand_source_arguments(parser):
    parser.add_argument("--hand-source", choices=("avp", "g7"), default="avp")
    add_g7_arguments(parser)


def add_g7_arguments(parser, *, require_port=False, require_profile=False):
    parser.add_argument("--glove-sdk-dir", type=Path, default=default_g7_sdk_dir(),
                        help="G7 SDK root, lib directory or runtime file (default: G7_SDK_DIR or platform SDK path)")
    parser.add_argument("--glove-port", required=require_port,
                        help="G7 serial port, e.g. COM5 or /dev/ttyACM0, separate from --hand-port")
    parser.add_argument("--glove-baudrate", type=int, default=921600)
    parser.add_argument("--glove-profile", type=Path, required=require_profile,
                        help="G7 SDK personal hand profile (BIN)")
    parser.add_argument("--glove-cache-dir", type=Path, help="G7 SDK parameter cache directory")


def default_g7_sdk_dir() -> Path:
    if override := os.environ.get("G7_SDK_DIR"):
        return Path(override).expanduser()
    if sys.platform == "win32":
        return Path.home() / "Desktop" / "G7_sdk_1.2.8_windows_x86_64"
    return Path.home() / "G7_sdk_1.2.8.7_linux_x86_64"


def same_serial_port(glove_port: str, hand_port: str) -> bool:
    if sys.platform == "win32":
        # Win32 accepts both COM10 and the extended device name \\.\COM10.
        def device_name(port):
            return port.strip().upper().removeprefix("\\\\.\\").removeprefix("\\\\?\\")

        return device_name(glove_port) == device_name(hand_port)
    return Path(glove_port).resolve() == Path(hand_port).resolve()


def create_hand_retargeter(args):
    """Load shared SG100 semantics with the selected input's joint overrides."""
    from sg100_teleop.retargeting.sg100_retargeter import SG100Retargeter
    return SG100Retargeter(
        args.semantics,
        reverse_base_joints=("thumb_j2",) if args.hand_source == "g7" else (),
        input_source=args.hand_source,
    )


class AVPHandSource:
    def __init__(self, ip, *, connection_timeout=30.0, verbose=False):
        self.ip = ip
        self.connection_timeout = connection_timeout
        self.verbose = verbose
        self.streamer = None
        self._seen = None

    def start(self):
        from avp_stream import VisionProStreamer
        self.streamer = VisionProStreamer(
            ip=self.ip, record=False, verbose=self.verbose,
            connection_timeout=self.connection_timeout,
        )

    def poll(self):
        from sg100_teleop.tracking.avp_source import get_hand_from_tracking
        tracking = self.streamer.get_latest()
        if tracking is None:
            return None
        seq = getattr(tracking, "frame_sequence", None)
        received = getattr(tracking, "received_monotonic_ns", None)
        valid = getattr(tracking, "right_hand_valid", None) is True
        if seq is None or received is None:
            return HandInputSample(None, None, 0, False, "AVP_MISSING_METADATA")
        identity = (seq, valid)
        if identity == self._seen:
            return None
        self._seen = identity
        hand = get_hand_from_tracking(tracking) if valid else None
        return HandInputSample(hand, seq, int(received), hand is not None,
                               "" if hand is not None else "AVP_INVALID_HAND")

    def close(self):
        # VisionProStreamer currently has no public shutdown API.
        pass


def create_hand_source(args):
    if args.hand_source == "g7":
        from sg100_teleop.tracking.g7_source import G7HandSource
        return G7HandSource(
            args.glove_sdk_dir, args.glove_port, baud=args.glove_baudrate,
            profile_path=args.glove_profile, cache_dir=args.glove_cache_dir,
            max_frame_age_s=args.tracking_timeout,
            connection_timeout=args.connection_timeout,
        )
    return AVPHandSource(args.ip, connection_timeout=args.connection_timeout,
                         verbose=args.verbose)
