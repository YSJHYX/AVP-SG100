"""Model real MODE_NULL feedback after D, unlike an always-MODE7 driver."""
from types import SimpleNamespace
import time

import numpy as np
import pytest

from sg100_teleop.control.arm_hand_enable import ArmHandEnableGate
from sg100_teleop.tests.test_sg100_restricted_avp_backend import FakeDriver
from sg100_teleop.robot.sg100_restricted_avp_backend import SG100RestrictedAVPBackend
from sg100_teleop.robot.sg100_driver import SG100HardwareMap
from sg100_teleop.sim.run_avp_arm_hand_sim import disarm_real_command_authority


class ModeDriver(FakeDriver):
    def __init__(self):
        super().__init__()
        self.serial_open = True
        self.echo = True
    def hold_passive(self):
        super().hold_passive()
        self.feedback = SimpleNamespace(valid=True, joint_modes=(0,)*11, received_monotonic_ns=time.monotonic_ns())
    def send_mode7_zero_output_sdk_targets(self, targets):
        result = super().send_mode7_zero_output_sdk_targets(targets)
        if self.echo:
            # Model feedback arriving on a later clock tick, as required by
            # the real enable gate even with Windows GetTickCount64.
            time.sleep(time.get_clock_info("monotonic").resolution)
            self.feedback = SimpleNamespace(valid=True, joint_modes=(7,)*11, received_monotonic_ns=time.monotonic_ns())
        return result


@pytest.fixture
def devices():
    driver = ModeDriver()
    hand = SG100RestrictedAVPBackend(driver, joint_allowlist=SG100HardwareMap().software_joint_order,
                                      tracking_spike_rad=1., max_cycle_delta_rad=.2, max_velocity_rad_s=4.)
    target = np.zeros(11)
    hand.anchor(target)
    class Arm:
        enabled = False
        stops = 0
        def set_enabled(self, value): self.enabled = value
        def stop_smooth(self): self.stops += 1; return 0
    arm = Arm()
    gate = ArmHandEnableGate(arm, hand, lambda: disarm_real_command_authority(arm, hand))
    return driver, hand, arm, gate, target


def test_old_direct_enable_reproduces_null_mode_failure(devices):
    driver, hand, _, _, target = devices
    hand.set_enabled(False)  # D
    hand.set_enabled(True)   # old A
    result = hand.submit(target, tracking_received_ns=time.monotonic_ns(), dt_s=.002)
    assert result.reason == "UNEXPECTED_RX_MODE" and not hand.enabled


def test_d_i_a_resumes_both_from_null_feedback(devices):
    driver, hand, arm, gate, target = devices
    for _ in range(3):
        gate.cancel(); disarm_real_command_authority(arm, hand)
        # I resets only the recorder; hardware stays in passive MODE_NULL.
        hand.set_enabled(False)
        assert driver.feedback.joint_modes == (0,)*11
        gate.request()
        assert gate.pending and not arm.enabled and not hand.enabled
        gate.poll(tracking_ready=True)
        assert not gate.pending and arm.enabled and hand.enabled
        result = hand.submit(target, tracking_received_ns=time.monotonic_ns(), dt_s=.002)
        assert result.accepted


def test_non7_or_pre_request_feedback_cannot_enable_arm(devices):
    driver, hand, arm, gate, _ = devices
    driver.echo = False
    hand.set_enabled(False)
    gate.request(); gate.poll(tracking_ready=True)
    assert gate.pending and not arm.enabled and not hand.enabled
    driver.feedback.joint_modes = (7,)*11
    driver.feedback.received_monotonic_ns = gate.requested_ns - 1
    gate.poll(tracking_ready=True)
    assert not arm.enabled and gate.pending


def test_resume_timeout_does_not_leave_arm_moving(devices):
    driver, hand, arm, gate, _ = devices
    driver.echo = False
    gate.request(); gate.requested_ns -= 1_000_000_000
    gate.poll(tracking_ready=True)
    assert "超时" in gate.error and not arm.enabled and not hand.enabled
    assert not gate.pending


def test_d_cancels_pending_enable_and_late_feedback_cannot_rearm(devices):
    driver, hand, arm, gate, _ = devices
    driver.echo = False; gate.request(); gate.cancel()
    driver.feedback = SimpleNamespace(valid=True, joint_modes=(7,)*11, received_monotonic_ns=time.monotonic_ns())
    gate.poll(tracking_ready=True)
    assert not arm.enabled and not hand.enabled


def test_tracking_loss_and_faults_do_not_enable(devices):
    driver, hand, arm, gate, _ = devices
    gate.request(); gate.poll(tracking_ready=False)
    assert not arm.enabled and not hand.enabled and gate.error
    gate.request(); driver.fault_active = True; gate.poll(tracking_ready=True)
    assert not arm.enabled and not hand.enabled and not gate.pending


def test_hand_safety_stop_disables_arm_without_loosening_spike_gate(devices):
    _, hand, arm, gate, target = devices
    gate.request(); gate.poll(tracking_ready=True)
    # Use a legal large change on index_j2 to trigger the existing 1-rad guard.
    target[4] = 1.5
    result = hand.submit(target, tracking_received_ns=time.monotonic_ns(), dt_s=.002)
    assert not result.accepted and result.reason == "TRACKING_SPIKE"
    gate.poll(tracking_ready=True)
    assert not arm.enabled and not hand.enabled and "TRACKING_SPIKE" in gate.error
