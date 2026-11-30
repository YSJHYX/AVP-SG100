"""Resume MODE7 with zero output before enabling either device."""
from __future__ import annotations

import time


class ArmHandEnableGate:
    def __init__(self, arm, hand, disarm, *, timeout_s=.5):
        self.arm, self.hand, self.disarm = arm, hand, disarm
        self.timeout_ns = int(timeout_s * 1e9)
        self.pending = False
        self.requested_ns = 0
        self.error = ""

    def request(self):
        if self.pending or (self.arm.enabled and self.hand.enabled):
            return
        if not self.hand.anchored or self.hand.estopped:
            raise RuntimeError("手部需要有效 C 锚点且没有急停锁存")
        self.disarm()
        self.error = ""
        # Last accepted, already mapped target; this handshake supplies zero
        # gains/output and must never be fabricated from unvalidated feedback.
        target = self.hand.resume_sdk_target()
        self.requested_ns = time.monotonic_ns()
        self.pending = True
        try:
            if self.hand.driver.send_mode7_zero_output_sdk_targets(target) is None:
                raise RuntimeError("手部 MODE7 恢复指令被拒绝")
        except Exception as exc:
            self._fail(str(exc))
            raise

    def cancel(self):
        self.pending = False

    def _fail(self, reason):
        self.pending = False
        self.error = reason
        try:
            self.disarm()
        except Exception as exc:
            self.error += f"；停止未确认：{exc}"

    def poll(self, *, tracking_ready):
        if not self.pending:
            # One device must not keep moving after the other's safety stop.
            if self.arm.enabled != self.hand.enabled:
                reason = self.hand.last_stop_reason or "机械臂或手部已停止"
                self._fail(f"臂手状态不一致，已停止双方：{reason}")
            return
        now = time.monotonic_ns()
        if not tracking_ready or not self.hand.anchored or self.hand.estopped:
            self._fail("AVP 跟踪或锚点失效；请结束并丢弃本条后重新建立锚点")
            return
        driver = self.hand.driver
        try:
            fault = driver.fault_active or not getattr(driver, "serial_open", True)
            feedback = driver.read_feedback()
        except Exception as exc:
            self._fail(f"手部恢复反馈异常：{exc}")
            return
        if fault:
            self._fail("手部故障或串口断开，双方保持停止")
            return
        if now - self.requested_ns > self.timeout_ns:
            self._fail("手部 MODE7 恢复超时，双方保持停止；请检查手部反馈")
            return
        if (feedback is None or not feedback.valid
                or not self.requested_ns < feedback.received_monotonic_ns <= now
                or now - feedback.received_monotonic_ns > self.hand.feedback_stall_ns
                or tuple(feedback.joint_modes) != (7,) * 11):
            return
        try:
            self.hand.set_enabled(True)
            self.arm.set_enabled(True)
            self.pending = False
        except Exception as exc:
            self._fail(str(exc))
