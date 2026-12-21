"""Humanhand G7 (ABI 4), using the vendor's public C API on Windows and Linux.

The worker owns SDK configuration/create/update/destroy on one thread as required
by hand_sdk.h. Vendor pinch optimization is disabled; retargeting coordinates pinch.
Importing this module neither loads the SDK nor opens a serial port.
"""

from __future__ import annotations

import ctypes as ct
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np

from sg100_teleop.tracking.hand_source import HandInputSample


class HhSdkConfig(ct.Structure):
    _fields_ = [
        ("struct_size", ct.c_uint32), ("serial_port", ct.c_char_p),
        ("baud", ct.c_int), ("hand", ct.c_int),
        ("profile_path", ct.c_char_p), ("cache_dir", ct.c_char_p),
    ]


class HhSdkCoil(ct.Structure):
    _fields_ = [
        ("pos_mm", ct.c_float * 3), ("quat_wxyz", ct.c_float * 4),
        ("accel_mps2", ct.c_float * 3), ("gyro_radps", ct.c_float * 3),
        ("confidence", ct.c_float), ("valid", ct.c_uint8),
        ("interference", ct.c_uint8), ("imu_valid", ct.c_uint8),
        ("_pad", ct.c_uint8),
    ]


class HhSdkJoint(ct.Structure):
    _fields_ = [("pos_m", ct.c_float * 3), ("quat_wxyz", ct.c_float * 4)]


class HhSdkFrame(ct.Structure):
    _fields_ = [
        ("struct_size", ct.c_uint32), ("abi_version", ct.c_uint32),
        ("input_seq", ct.c_uint64), ("device_sample_index", ct.c_uint32),
        ("status", ct.c_int32), ("decode_ns", ct.c_int64),
        ("solved_ns", ct.c_int64), ("hand", ct.c_uint8),
        ("device_online", ct.c_uint8), ("forearm_live", ct.c_uint8),
        ("forearm_held", ct.c_uint8), ("input_discontinuous", ct.c_uint8),
        ("mag_guard_reset", ct.c_uint8), ("stale", ct.c_uint8),
        ("time_synchronized", ct.c_uint8),
        ("forearm_source_seq", ct.c_uint64),
        ("forearm_source_decode_ns", ct.c_int64),
        ("capture_overflow", ct.c_uint32), ("connection_epoch", ct.c_uint32),
        ("coils", HhSdkCoil * 6), ("tx_accel_mps2", ct.c_float * 3),
        ("tx_gyro_radps", ct.c_float * 3), ("tx_imu_valid", ct.c_uint8),
        ("pps_holdover", ct.c_uint8), ("pps_age_10ms", ct.c_uint16),
        ("palm_joints", HhSdkJoint * 21), ("forearm_joints", HhSdkJoint * 22),
    ]


class HhSdkCalibEvent(ct.Structure):
    _fields_ = [
        ("phase", ct.c_int32), ("step", ct.c_int32),
        ("step_count", ct.c_int32), ("gesture", ct.c_int32),
        ("seconds_left", ct.c_int32), ("detail", ct.c_int32),
    ]


HhSdkCalibCallback = ct.CFUNCTYPE(ct.c_int, ct.POINTER(HhSdkCalibEvent), ct.c_void_p)


def _g7_library_path(sdk_dir: str | Path) -> Path:
    path = Path(sdk_dir).expanduser().resolve()
    name = "hand_runtime.dll" if sys.platform == "win32" else "libhand_runtime.so"
    if path.suffix.lower() == Path(name).suffix:
        return path
    if (path / name).is_file() or path.name.lower() == "lib":
        return path / name
    return path / "lib" / name


def load_g7_library(sdk_dir: str | Path):
    """Validate ABI before passing any structures to native code."""
    if ct.sizeof(ct.c_void_p) != 8:
        raise RuntimeError("G7 requires 64-bit Python and a matching 64-bit SDK")
    expected = (40, 60, 28, 1664, 72, 460, 1048)
    actual = (
        ct.sizeof(HhSdkConfig), ct.sizeof(HhSdkCoil), ct.sizeof(HhSdkJoint),
        ct.sizeof(HhSdkFrame), HhSdkFrame.coils.offset,
        HhSdkFrame.palm_joints.offset, HhSdkFrame.forearm_joints.offset,
    )
    if actual != expected:
        raise RuntimeError(f"G7 ctypes ABI mismatch: {actual} != {expected}")
    library_path = _g7_library_path(sdk_dir)
    if not library_path.is_file():
        raise FileNotFoundError(
            f"G7 runtime not found: {library_path}. Set --glove-sdk-dir or G7_SDK_DIR."
        )
    try:
        if sys.platform == "win32":
            # Keep the vendor's TensorFlow Lite and MSVC DLLs local to this load.
            with os.add_dll_directory(str(library_path.parent)):
                lib = ct.CDLL(str(library_path))
        else:
            lib = ct.CDLL(str(library_path))
    except OSError as exc:
        raise RuntimeError(
            f"Cannot load {library_path}. Check the 64-bit SDK and its dependencies "
            f"in {library_path.parent}: {exc}"
        ) from exc
    try:
        _bind_g7_api(lib)
    except AttributeError as exc:
        raise RuntimeError(f"Missing G7 SDK function in {library_path}: {exc}") from exc
    return lib


def _bind_g7_api(lib):
    lib.hh_sdk_abi_version.argtypes = []
    lib.hh_sdk_abi_version.restype = ct.c_int
    abi = lib.hh_sdk_abi_version()
    if abi != 4:
        raise RuntimeError(f"G7 SDK ABI 4 is required, found ABI {abi} in {lib._name}")
    lib.hh_sdk_create.argtypes = [ct.POINTER(HhSdkConfig)]
    lib.hh_sdk_create.restype = ct.c_void_p
    lib.hh_sdk_set_pinch_enabled.argtypes = [ct.c_void_p, ct.c_int]
    lib.hh_sdk_set_pinch_enabled.restype = ct.c_int
    lib.hh_sdk_get_pinch_enabled.argtypes = [ct.c_void_p, ct.POINTER(ct.c_int)]
    lib.hh_sdk_get_pinch_enabled.restype = ct.c_int
    lib.hh_sdk_update.argtypes = [ct.c_void_p]
    lib.hh_sdk_update.restype = ct.c_int
    lib.hh_sdk_get_latest_frame.argtypes = [ct.c_void_p, ct.POINTER(HhSdkFrame)]
    lib.hh_sdk_get_latest_frame.restype = ct.c_int
    lib.hh_sdk_hand.argtypes = [ct.c_void_p]
    lib.hh_sdk_hand.restype = ct.c_int
    for name in ("hh_sdk_calib_general", "hh_sdk_calib_pinch"):
        function = getattr(lib, name)
        function.argtypes = [ct.c_void_p, HhSdkCalibCallback, ct.c_void_p]
        function.restype = ct.c_int
    lib.hh_sdk_calib_cancel.argtypes = [ct.c_void_p]
    lib.hh_sdk_calib_cancel.restype = ct.c_int
    lib.hh_sdk_destroy.argtypes = [ct.c_void_p]
    lib.hh_sdk_destroy.restype = None


def disable_sdk_pinch(lib, handle):
    """Call only on the SDK owner thread while no calibration/update is active."""
    result = lib.hh_sdk_set_pinch_enabled(handle, 0)
    if result != 0:
        raise RuntimeError(f"G7 set_pinch_enabled(0) failed: code={result}")
    pinch_enabled = ct.c_int(-1)
    result = lib.hh_sdk_get_pinch_enabled(handle, ct.byref(pinch_enabled))
    if result != 0:
        raise RuntimeError(f"G7 get_pinch_enabled failed: code={result}")
    if pinch_enabled.value != 0:
        raise RuntimeError(f"G7 SDK pinch optimization is still enabled: {pinch_enabled.value}")


def g7_joints_to_hand(positions) -> np.ndarray:
    """21 G7 points (metres) -> the existing 25-point feature extractor.

    G7 provides wrist + four points per finger. AVP's four extra finger
    metacarpal points are approximated behind each MCP along the palm's
    longitudinal axis. No robot angles or joint signs are mapped here.
    The extractor rebuilds its palm basis, so the G7 right-hand axis rotation
    cancels without a hardcoded rotation or a second retargeting table.
    """
    positions = np.asarray(positions, dtype=np.float64)
    if positions.shape != (21, 3) or not np.all(np.isfinite(positions)):
        raise ValueError("G7 positions must be a finite (21, 3) array in metres")
    palm_axis = positions[9] - positions[0]
    if np.linalg.norm(palm_axis) < 1e-6:
        raise ValueError("G7 palm has zero length")
    hand = np.tile(np.eye(4), (25, 1, 1))
    hand[0, :3, 3] = positions[0]
    hand[1:5, :3, 3] = positions[1:5]
    for g7_start, avp_meta in ((5, 5), (9, 10), (13, 15), (17, 20)):
        hand[avp_meta, :3, 3] = positions[g7_start] - 0.5 * palm_axis
        hand[avp_meta + 1:avp_meta + 5, :3, 3] = positions[g7_start:g7_start + 4]
    return hand


class G7HandSource:
    def __init__(self, sdk_dir, serial_port, *, profile_path=None, cache_dir=None,
                 baud=921600, max_frame_age_s=0.1, connection_timeout=30.0):
        self.sdk_dir = sdk_dir
        self.serial_port = serial_port
        self.profile_path = profile_path
        self.cache_dir = cache_dir
        self.baud = baud
        self.max_age_ns = int(max_frame_age_s * 1e9)
        self.connection_timeout = connection_timeout
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._lock = threading.Lock()
        self._sample = None
        self._pending_invalid = None
        self._error = None
        self._seen = None
        self._thread = None
        self._epoch = None
        self._library = None

    def load_library(self):
        """Check the runtime before hardware startup, without opening the glove."""
        if self._library is None:
            self._library = load_g7_library(self.sdk_dir)
        return self._library

    def start(self):
        self._thread = threading.Thread(target=self._run, name="g7-sdk", daemon=True)
        self._thread.start()
        if not self._ready.wait(self.connection_timeout):
            self._stop.set()
            raise TimeoutError("G7 connection timed out")
        self._raise_error()

    def _run(self):
        handle = None
        try:
            lib = self.load_library()
            cfg = HhSdkConfig()
            cfg.struct_size = ct.sizeof(cfg)
            cfg.serial_port = os.fsencode(self.serial_port)
            cfg.baud = self.baud
            # AUTO detects the board's hand rather than relabelling a left glove.
            cfg.hand = 0
            cfg.profile_path = os.fsencode(Path(self.profile_path).expanduser()) if self.profile_path else None
            cfg.cache_dir = os.fsencode(Path(self.cache_dir).expanduser()) if self.cache_dir else None
            handle = lib.hh_sdk_create(ct.byref(cfg))
            if not handle:
                raise ConnectionError(f"G7 create failed: {self.serial_port}")
            # Configure once on the SDK owner thread, before publishing any frames.
            # Keep fingertip geometry unmodified by SDK pinch; use our retargeter.
            disable_sdk_pinch(lib, handle)
            self._ready.set()
            frame = HhSdkFrame()
            frame.struct_size = ct.sizeof(frame)
            while not self._stop.is_set():
                rc = lib.hh_sdk_update(handle)
                if rc not in (0, 3, 4, 7, 8):
                    raise ConnectionError(f"G7 update failed: code={rc}")
                if rc == 7:
                    self._stop.wait(0.001)
                    continue
                result = lib.hh_sdk_get_latest_frame(handle, ct.byref(frame))
                if result == 3:
                    self._stop.wait(0.001)
                    continue
                if result != 0:
                    raise RuntimeError(f"G7 get_latest_frame failed: code={result}")
                sample = self._convert_frame(frame)
                # A failed update cannot authorize output. Keep any more
                # specific frame diagnosis (e.g. NO_SIGNAL) for the operator.
                if rc in (3, 4, 8) and sample.valid:
                    sample = HandInputSample(None, sample.sequence, sample.received_monotonic_ns,
                                             False, f"G7_UPDATE_{rc}")
                with self._lock:
                    self._sample = sample
                    if not sample.valid:
                        self._pending_invalid = sample
                if rc != 0:
                    self._stop.wait(0.001)
        except BaseException as exc:
            with self._lock:
                self._error = exc
        finally:
            self._ready.set()
            if handle:
                lib.hh_sdk_destroy(handle)

    def _convert_frame(self, frame):
        if frame.abi_version != 4:
            raise RuntimeError(f"G7 frame ABI mismatch: {frame.abi_version}")
        if frame.hand != 2:
            raise ValueError("The configured SG100 right hand requires a right G7 glove")
        # The Windows SDK uses QueryPerformanceCounter. Python 3.12's
        # monotonic_ns() uses GetTickCount64, which has a different epoch.
        # Validate in SDK time, then preserve the frame's age for the watchdog.
        monotonic_now = time.monotonic_ns()
        now = time.perf_counter_ns() if sys.platform == "win32" else monotonic_now
        age_ns = now - frame.decode_ns
        reason = ""
        if not frame.device_online:
            reason = "G7_OFFLINE"
        elif frame.status != 0:
            reason = f"G7_STATUS_{frame.status}"
        elif (frame.stale or not 0 < frame.decode_ns <= frame.solved_ns <= now
              or age_ns > self.max_age_ns):
            reason = "G7_STALE"
        elif not frame.input_seq:
            reason = "G7_MISSING_SEQUENCE"
        elif frame.input_discontinuous or frame.mag_guard_reset:
            reason = "G7_DISCONTINUITY"
        elif self._epoch is not None and self._epoch != frame.connection_epoch:
            reason = "G7_CONNECTION_CHANGED"
        self._epoch = int(frame.connection_epoch)
        # capture_overflow is a cumulative counter; input_discontinuous marks
        # the affected sample. Forearm/PPS are not needed for local finger control.
        hand = None
        if not reason:
            try:
                hand = g7_joints_to_hand([list(j.pos_m) for j in frame.palm_joints])
            except ValueError as exc:
                reason = str(exc)
        return HandInputSample(
            hand, (int(frame.connection_epoch), int(frame.input_seq)),
            monotonic_now - age_ns, not reason, reason,
        )

    def _raise_error(self):
        with self._lock:
            error = self._error
        if error is not None:
            raise RuntimeError(f"G7 input failed: {error}") from error

    def poll(self):
        self._raise_error()
        with self._lock:
            sample = self._pending_invalid or self._sample
            self._pending_invalid = None
        if sample is None:
            return None
        # Include validity in identity so a status transition on the same
        # native frame immediately revokes command authority.
        identity = (sample.sequence, sample.valid, sample.reason)
        if identity == self._seen:
            return None
        self._seen = identity
        return sample

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
