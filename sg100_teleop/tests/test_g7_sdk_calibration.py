"""Exercise the SDK calibration entry point without opening a serial port."""

import ctypes as ct
from pathlib import Path
import queue
import signal
import threading
from types import SimpleNamespace

import pytest

from sg100_teleop.calibration import calibrate_g7
from sg100_teleop.calibration.calibrate_g7 import (
    CalibrationCancelled, G7CalibrationJob, format_calibration_event,
)
from sg100_teleop.tracking.g7_source import HhSdkCalibEvent


def arguments(tmp_path, mode="general"):
    return SimpleNamespace(
        glove_sdk_dir=Path("unused"), glove_port="unused", glove_baudrate=921600,
        glove_profile=tmp_path / "profiles/right.bin", glove_cache_dir=None, mode=mode,
    )


class FakeSDK:
    def __init__(self, *, hand=2, results=None):
        self.hand = hand
        self.results = results or {}
        self.calls = []
        self.pinch_enabled = 1
        self.profile = None
        self.calibrating = False
        self.create_result = 1
        self.write_profile = True

    def record(self, name):
        self.calls.append((name, threading.get_ident()))

    def hh_sdk_create(self, cfg):
        self.record("create")
        assert cfg._obj.hand == 0
        self.profile = Path(cfg._obj.profile_path.decode())
        return self.create_result

    def hh_sdk_hand(self, handle):
        self.record("hand")
        return self.hand

    def hh_sdk_set_pinch_enabled(self, handle, value):
        assert not self.calibrating
        self.record("set_pinch")
        self.pinch_enabled = value
        return 0

    def hh_sdk_get_pinch_enabled(self, handle, out):
        assert not self.calibrating
        self.record("get_pinch")
        out._obj.value = self.pinch_enabled
        return 0

    def calibrate(self, mode, callback):
        self.record(mode)
        assert self.pinch_enabled == 0
        self.calibrating = True
        try:
            gesture = 1 if mode == "general" else 5
            for phase, seconds, detail in ((1, 3, 0), (1, 3, 0), (2, 0, 0), (3, 0, 5), (4, 0, 0)):
                event = HhSdkCalibEvent(phase, 1, 4, gesture, seconds, detail)
                if callback(ct.byref(event), None):
                    return 6
            result = self.results.get(mode, 0)
            if result == 0 and self.write_profile:
                self.profile.write_bytes(b"HHP1" + mode.encode())
            return result
        finally:
            self.calibrating = False

    def hh_sdk_calib_general(self, handle, callback, user):
        return self.calibrate("general", callback)

    def hh_sdk_calib_pinch(self, handle, callback, user):
        return self.calibrate("pinch", callback)

    def hh_sdk_calib_cancel(self, handle):
        self.record("cancel")
        return 0

    def hh_sdk_destroy(self, handle):
        assert not self.calibrating
        self.record("destroy")


def start_job(monkeypatch, args, sdk):
    monkeypatch.setattr(calibrate_g7, "load_g7_library", lambda _: sdk)
    job = G7CalibrationJob(args)
    job.start()
    return job


def finish_job(job):
    assert job.done.wait(2), "SDK calibration did not finish"
    job.join()


def messages(job):
    result = []
    while True:
        try:
            result.append(job.messages.get_nowait())
        except queue.Empty:
            return result


@pytest.mark.parametrize("mode,stages", [
    ("general", ["general"]), ("pinch", ["pinch"]), ("both", ["general", "pinch"]),
])
def test_calibration_modes_owner_thread_and_pinch_remains_disabled(monkeypatch, tmp_path, mode, stages):
    args = arguments(tmp_path, mode)
    sdk = FakeSDK()
    job = start_job(monkeypatch, args, sdk)
    finish_job(job)
    assert job.error is None
    assert job.completed_modes == stages
    names = [name for name, _ in sdk.calls]
    assert names[:4] == ["create", "hand", "set_pinch", "get_pinch"]
    assert [name for name in names if name in ("general", "pinch")] == stages
    assert names[-1] == "destroy"
    assert len({tid for _, tid in sdk.calls}) == 1
    assert sdk.calls[0][1] != threading.get_ident()
    assert sdk.pinch_enabled == 0
    assert args.glove_profile.read_bytes() == b"HHP1" + stages[-1].encode()
    output = messages(job)
    assert sum("准备倒计时" in line for line in output) == len(stages)
    assert any("姿势不符合要求" in line for line in output)
    assert any("正在计算个人手型" in line for line in output)


@pytest.mark.parametrize("results,completed", [
    ({"general": 4}, []), ({"pinch": 3}, ["general"]),
])
def test_failed_stage_aborts_and_reports_saved_stages(monkeypatch, tmp_path, results, completed):
    args = arguments(tmp_path, "both")
    sdk = FakeSDK(results=results)
    job = start_job(monkeypatch, args, sdk)
    finish_job(job)
    assert isinstance(job.error, RuntimeError)
    assert "code=" in str(job.error)
    assert job.completed_modes == completed
    if completed:
        assert args.glove_profile.read_bytes() == b"HHP1general"
        assert "HH_SDK_ERR_NOT_READY" in str(job.error)
    else:
        assert not args.glove_profile.exists()
        assert not any(name == "pinch" for name, _ in sdk.calls)
    assert sdk.calls[-1][0] == "destroy"


@pytest.mark.parametrize("scenario", ["left", "create_failed", "missing_profile"])
def test_connection_and_output_validation(monkeypatch, tmp_path, scenario):
    sdk = FakeSDK(hand=1 if scenario == "left" else 2)
    sdk.create_result = 0 if scenario == "create_failed" else 1
    sdk.write_profile = scenario != "missing_profile"
    job = start_job(monkeypatch, arguments(tmp_path), sdk)
    finish_job(job)
    assert job.error is not None
    assert not job.completed_modes
    names = [name for name, _ in sdk.calls]
    if scenario == "left":
        assert "右手" in str(job.error)
        assert names == ["create", "hand", "destroy"]
    elif scenario == "create_failed":
        assert "创建失败" in str(job.error)
        assert names == ["create"]
    else:
        assert "不存在或为空" in str(job.error)
        assert names[-1] == "destroy"


def test_cancel_can_interrupt_native_solve_without_waiting_for_callback(monkeypatch, tmp_path):
    solving = threading.Event()
    cancelled = threading.Event()

    class BlockingSDK(FakeSDK):
        def hh_sdk_calib_general(self, handle, callback, user):
            self.record("general")
            solving.set()
            assert cancelled.wait(2)
            return 6

        def hh_sdk_calib_cancel(self, handle):
            self.record("cancel")
            cancelled.set()
            return 0

    sdk = BlockingSDK()
    job = start_job(monkeypatch, arguments(tmp_path), sdk)
    try:
        assert solving.wait(2)
    finally:
        job.cancel()
        finish_job(job)
    assert isinstance(job.error, CalibrationCancelled)
    owner = sdk.calls[0][1]
    assert all(tid == owner for name, tid in sdk.calls if name != "cancel")
    assert next(tid for name, tid in sdk.calls if name == "cancel") == threading.get_ident()
    count = len(sdk.calls)
    job.cancel()  # No native call can reach the destroyed handle.
    assert len(sdk.calls) == count
    assert sdk.calls[-1][0] == "destroy"


def test_callback_observes_cancellation_before_next_native_stage(monkeypatch, tmp_path):
    sdk = FakeSDK()
    monkeypatch.setattr(calibrate_g7, "load_g7_library", lambda _: sdk)
    job = G7CalibrationJob(arguments(tmp_path, "both"))

    def cancel_in_callback_boundary(handle, callback, user):
        job.cancel()
        event = HhSdkCalibEvent(1, 1, 4, 1, 3, 0)
        assert callback(ct.byref(event), None) == 1
        return 6

    sdk.hh_sdk_calib_general = cancel_in_callback_boundary
    job.start()
    finish_job(job)
    assert isinstance(job.error, CalibrationCancelled)
    assert not job.completed_modes
    assert not any(name == "pinch" for name, _ in sdk.calls)


def test_cli_success_and_signal_handlers_restored(monkeypatch, tmp_path, capsys):
    sdk = FakeSDK()
    monkeypatch.setattr(calibrate_g7, "load_g7_library", lambda _: sdk)
    before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    output = tmp_path / "right.bin"
    assert calibrate_g7.main(["--glove-port", "unused", "--glove-profile", str(output)]) == 0
    text = capsys.readouterr().out
    assert "--glove-profile" in text
    assert "归一化 YAML 仍需单独标定" in text
    assert {sig: signal.getsignal(sig) for sig in before} == before


def test_cli_pinch_requires_existing_general_profile_before_connect(monkeypatch, tmp_path):
    monkeypatch.setattr(calibrate_g7, "load_g7_library", lambda _: pytest.fail("Must not open SDK"))
    with pytest.raises(SystemExit) as error:
        calibrate_g7.main(["--glove-port", "unused", "--glove-profile", str(tmp_path / "missing.bin"),
                           "--mode", "pinch"])
    assert error.value.code == 2


def test_cli_sigterm_cancels_blocking_sdk_and_releases_handle(monkeypatch, tmp_path, capsys):
    cancelled = threading.Event()

    class InterruptedSDK(FakeSDK):
        def hh_sdk_calib_general(self, handle, callback, user):
            self.record("general")
            signal.raise_signal(signal.SIGTERM)
            assert cancelled.wait(2)
            return 6

        def hh_sdk_calib_cancel(self, handle):
            self.record("cancel")
            cancelled.set()
            return 0

    sdk = InterruptedSDK()
    monkeypatch.setattr(calibrate_g7, "load_g7_library", lambda _: sdk)
    before = signal.getsignal(signal.SIGTERM)
    assert calibrate_g7.main([
        "--glove-port", "unused", "--glove-profile", str(tmp_path / "right.bin"),
    ]) == 130
    assert "取消" in capsys.readouterr().err
    assert sdk.calls[-1][0] == "destroy"
    assert signal.getsignal(signal.SIGTERM) == before


def test_zero_capture_seconds_means_wait_for_frames_not_countdown():
    text = format_calibration_event(HhSdkCalibEvent(2, 1, 4, 1, 0, 0))
    assert "保持不动" in text and "有效帧" in text
    assert "剩余 0 秒" not in text
