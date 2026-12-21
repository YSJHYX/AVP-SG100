"""Receive the RealmanRM65B_VR_Teleop Unity controller stream."""

from dataclasses import dataclass
import math
import re
import socket
import time

import numpy as np
from scipy.spatial.transform import Rotation


META_TCP_PORT = 5555
MAX_LINE_BYTES = 16384


@dataclass(frozen=True)
class MetaControllerFrame:
    pose: np.ndarray
    tracking_enabled: bool
    sequence: int | None
    unity_time_s: float | None


@dataclass(frozen=True)
class MetaWristSample:
    sequence: int
    received_monotonic_ns: int
    wrist: np.ndarray | None
    paused: bool
    reason: str = ""
    # Only the independent calibration tool needs the unheld Unity position.
    raw_position: np.ndarray | None = None


def parse_controller_line(line: bytes) -> MetaControllerFrame:
    """Read 9-field legacy and 11-field timestamped Unity motion records."""
    fields = line.strip().split(b",")
    if len(fields) not in (9, 11):
        raise ValueError("Expected a 9- or 11-field Quest controller record")
    values = [float(field) for field in fields[:9]]
    if not all(map(math.isfinite, values)) or values[7] not in (0, 1):
        raise ValueError("Invalid Quest pose or tracking flag")
    quaternion = np.array(values[3:7])
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("Invalid Quest quaternion")
    sequence = int(fields[9]) if len(fields) == 11 else None
    unity_time_s = float(fields[10]) if len(fields) == 11 else None
    if sequence is not None and (sequence < 0 or not math.isfinite(unity_time_s) or unity_time_s < 0):
        raise ValueError("Invalid Quest sequence or clock")

    # Unity already sends metres in forward/left/up and quaternion XYZW in
    # that basis. Use the normal AVP -> TCP configuration downstream.
    pose = np.eye(4)
    pose[:3, 3] = values[:3]
    pose[:3, :3] = Rotation.from_quat(quaternion / norm).as_matrix()
    return MetaControllerFrame(pose, bool(values[7]), sequence, unity_time_s)


class MetaPoseClutch:
    """Hold the preceding pose and absorb controller travel during a pause."""

    def __init__(self):
        self._output = None
        self._paused = False
        self._translation = np.zeros(3)
        self._rotation = np.eye(3)

    def update(self, pose: np.ndarray, *, paused: bool) -> np.ndarray:
        if paused and self._output is not None:
            self._paused = True
            return self._output.copy()
        if self._paused and self._output is not None:
            self._translation = self._output[:3, 3] - pose[:3, 3]
            self._rotation = pose[:3, :3].T @ self._output[:3, :3]
        self._paused = paused
        self._output = pose.copy()
        self._output[:3, 3] += self._translation
        self._output[:3, :3] = pose[:3, :3] @ self._rotation
        return self._output.copy()


class MetaWristSource:
    """Nonblocking TCP input. Holding a pose never refreshes its timestamp."""

    def __init__(self, host: str, port: int, *, connection_timeout: float):
        self.host = host
        self.port = port
        self.connection_timeout = connection_timeout
        self._socket = None
        self._buffer = bytearray()
        self._latest = None
        self._clutch = MetaPoseClutch()
        self._sequence = 0
        self.last_invalid_sequence = 0
        self._last_unity_sequence = None
        self._last_unity_time_s = None
        self.no_sample_reason = "TCP_DISCONNECTED"

    def start(self):
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.connection_timeout)
        except OSError as exc:
            raise ConnectionError(
                f"Meta TCP {self.host}:{self.port} 连接失败，请确认 Unity Main 场景已进入 Play "
                f"并监听该地址和端口。{exc}"
            ) from exc
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setblocking(False)
        except BaseException:
            sock.close()
            raise
        self._socket = sock
        self.no_sample_reason = "NO_FRAME"

    def close(self):
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        self._latest = None
        self._buffer.clear()
        self.no_sample_reason = "TCP_DISCONNECTED"

    def _publish(self, wrist, *, paused: bool, reason: str = "", raw_position=None):
        self._sequence += 1
        if wrist is None:
            self.last_invalid_sequence = self._sequence
        self._latest = MetaWristSample(
            self._sequence, time.monotonic_ns(), wrist, paused, reason, raw_position
        )

    def _receive_line(self, line: bytes):
        if not line.strip() or line.startswith(b"#VR_DIAG "):
            return
        if line.startswith(b"#VR_INPUT_INVALID "):
            # Unity sends a short reason code. Never echo arbitrary TCP text.
            code = line.removeprefix(b"#VR_INPUT_INVALID ").strip()
            reason = code.decode("ascii") if re.fullmatch(rb"[a-z0-9_]{1,80}", code) else "VR_INPUT_INVALID"
            self._publish(None, paused=True, reason=reason)
            return
        try:
            frame = parse_controller_line(line)
        except (ValueError, OverflowError):
            self._publish(None, paused=True, reason="INVALID_RECORD")
            return
        if frame.sequence is not None:
            if self._last_unity_sequence is not None and frame.sequence <= self._last_unity_sequence:
                return
            if self._last_unity_time_s is not None and frame.unity_time_s <= self._last_unity_time_s:
                return
            self._last_unity_sequence = frame.sequence
            self._last_unity_time_s = frame.unity_time_s
        paused = not frame.tracking_enabled
        self._publish(self._clutch.update(frame.pose, paused=paused), paused=paused,
                      raw_position=frame.pose[:3, 3].copy())

    def get_latest(self) -> MetaWristSample | None:
        if self._socket is None:
            return None
        # Drain recent input without letting an oversized TCP backlog starve
        # the teleop loop or refresh an arbitrarily old frame.
        for _ in range(16):
            try:
                data = self._socket.recv(4096)
            except BlockingIOError:
                return self._latest
            except OSError:
                data = b""
            if not data:
                self.close()
                return None
            self._buffer.extend(data)
            lines = self._buffer.split(b"\n")
            self._buffer = lines.pop()
            if len(self._buffer) > MAX_LINE_BYTES or any(len(line) > MAX_LINE_BYTES for line in lines):
                self.close()
                self.no_sample_reason = "TCP_RECORD_TOO_LONG"
                return None
            for line in lines:
                self._receive_line(line)
        self._latest = None
        self.no_sample_reason = "TCP_BACKLOG"
        return None
