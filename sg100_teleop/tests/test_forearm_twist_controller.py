"""Offline J6 regression cases. All AVP inputs are synthetic world transforms."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sg100_teleop.control.forearm_twist_controller import (
    ForearmTwistController, checked_rotation,
)
from sg100_teleop.sim.run_avp_arm_hand_sim import extract_forearm_axis


DT_NS = 20_000_000
Q0 = np.radians(-73.636)


def rot(axis, degrees):
    return Rotation.from_euler(axis, degrees, degrees=True).as_matrix()


def sample(forearm, *, wrist=None, translation=(0, 0, 0)):
    hand = np.tile(np.eye(4), (27, 1, 1))
    hand[0, :3, :3] = wrist if wrist is not None else forearm
    hand[25, :3, :3] = forearm
    hand[26, :3, 3] = -0.25 * forearm[:, 2]
    hand[:, :3, 3] += translation
    return hand


class Arm:
    def __init__(self):
        self.control = ForearmTwistController(-6.28, 6.28, diagnostics=True)
        self.control.reset(Q0)
        self.ns = 0

    def observe(self, hand, dt=DT_NS):
        self.ns += dt
        return self.control.update(hand, extract_forearm_axis(hand), self.ns)

    def turn(self, start, stop, frames=30, base=np.eye(3)):
        for angle in np.linspace(start, stop, frames + 1):
            self.observe(sample(base @ rot("z", angle)))
        for _ in range(8):
            self.observe(sample(base @ rot("z", stop)))
        return np.degrees(self.control.goal - Q0)


def test_translation_wrist_flexion_grasp_and_moving_axis_do_not_twist():
    arm = Arm()
    for i in range(101):
        hand = sample(np.eye(3), wrist=rot("x", i) @ rot("y", i),
                      translation=(i / 500, -i / 400, i / 600))
        hand[1:25, 1, 3] += i / 900
        assert arm.observe(hand) == Q0
    assert abs(arm.control.comparison_rad[0]) > .1
    assert arm.control.comparison_rad[1] == 0
    # Two sequential swings about local Y and local X previously gave -8.21°.
    for i in range(31):
        assert arm.observe(sample(rot("y", i))) == Q0
    for i in range(31):
        assert arm.observe(sample(rot("y", 30) @ rot("x", i))) == Q0
    base = rot("y", 30) @ rot("x", 30)
    assert arm.turn(0, 20, base=base) == pytest.approx(20)
    assert arm.turn(20, 0, base=base) == pytest.approx(0, abs=1e-9)


@pytest.mark.parametrize("turn, frames", [(20, 30), (-20, 30), (6, 100)])
def test_bidirectional_and_slow_twist_hold_at_rest(turn, frames):
    arm = Arm()
    assert arm.turn(0, turn, frames) == pytest.approx(turn)
    assert arm.control.state == "HOLD"
    held = arm.control.goal
    for i in range(100):
        assert arm.observe(sample(rot("z", turn + (-1)**i * .25))) == held


def test_simultaneous_swing_and_twist_in_arbitrary_world_basis():
    arm = Arm()
    world = rot("xyz", [35, -40, 70])
    for i in range(61):
        pose = world @ rot("y", i) @ rot("z", i / 2)
        arm.observe(sample(pose))
    arm.observe(sample(pose))
    assert np.degrees(arm.control.goal - Q0) == pytest.approx(30)


def test_cross_pi_and_reverse_from_limits_without_windup():
    arm = Arm()
    assert arm.turn(170, 190) == pytest.approx(20)
    assert arm.turn(190, 300, 110) == pytest.approx(90)
    assert arm.turn(300, 280) == pytest.approx(70)
    arm.control.reset(6.21)
    arm.turn(0, 30)
    assert arm.control.goal == pytest.approx(6.28)
    arm.control.reset(-6.21)
    arm.turn(0, -30)
    assert arm.control.goal == pytest.approx(-6.28)


@pytest.mark.parametrize("kind", ["legacy", "zero", "nan", "reflected", "axis_flip",
                                  "spike", "duplicate", "backwards", "gap"])
def test_invalid_sample_and_recovery_never_integrate_across_gap(kind):
    arm = Arm()
    arm.turn(0, 25)
    held = arm.control.goal
    dt = DT_NS
    bad = sample(rot("z", 26))
    if kind == "legacy":
        bad = bad[:25]
    elif kind == "zero":
        bad[26] = bad[25]
    elif kind == "nan":
        bad[25, 0, 0] = np.nan
    elif kind == "reflected":
        bad[25, :3, 0] *= -1
    elif kind == "axis_flip":
        bad[26, 2, 3] *= -1
    elif kind == "spike":
        bad = sample(rot("z", 85))
    else:
        dt = {"duplicate": 0, "backwards": -1, "gap": 300_000_000}[kind]
    assert arm.observe(bad, dt) == held
    for _ in range(8):
        assert arm.observe(sample(rot("z", -50))) == held
    assert arm.turn(-50, -40) == pytest.approx(35)


def test_median_and_sustained_onset_reject_short_motion_and_idle_noise():
    arm = Arm()
    rng = np.random.default_rng(123)
    for angle in [0, 5, 0, 0, 2, 4, 4, 4, 0, 0, *rng.uniform(-.4, .4, 500)]:
        assert arm.observe(sample(rot("z", angle))) == Q0
    assert arm.control.state == "HOLD"


def test_invalidate_during_motion_discards_unexecuted_target():
    arm = Arm()
    for i in range(20):
        arm.observe(sample(rot("z", i)))
    assert arm.control.state == "ROTATING"
    sent = Q0 + .03
    arm.control.invalidate(sent)
    for i in range(10):
        assert arm.observe(sample(rot("z", -80))) == sent
    arm.control.reset(.07)
    assert arm.observe(sample(rot("z", 170))) == .07


def test_normalization_only_repairs_roundoff():
    r = rot("x", 30)
    repaired = checked_rotation(r * (1 + 1e-6))
    np.testing.assert_allclose(repaired, r, atol=1e-12)
    for bad in [r * 1.01, np.diag([1., 1., -1.]), np.full((3, 3), np.nan)]:
        with pytest.raises(ValueError):
            checked_rotation(bad)


def test_alternating_noise_after_turn_does_not_keep_rotating():
    arm = Arm()
    for i in range(20):
        arm.observe(sample(rot("z", i)))
    assert arm.control.state == "ROTATING"
    for i in range(12):
        arm.observe(sample(rot("z", 19 + (-1)**i * .35)))
    assert arm.control.state == "HOLD"
    held = arm.control.goal
    for i in range(100):
        assert arm.observe(sample(rot("z", 19 + (-1)**i * .35))) == held


def test_slow_twist_with_frame_noise_still_engages():
    arm = Arm()
    for i, jitter in enumerate(np.random.default_rng(42).normal(0, .1, 121)):
        # Turn 5 degrees over one second at 60 Hz, then rest for one second.
        angle = 5 * min(i, 60) / 60 + jitter
        arm.observe(sample(rot("z", angle)), dt=16_666_667)
    assert arm.control.state == "HOLD"
    assert np.degrees(arm.control.goal - Q0) == pytest.approx(5, abs=.3)


def test_wrist_roll_runner_in_mujoco(monkeypatch, tmp_path, capsys):
    """Run the actual runner with a synthetic AVP, clock and headless viewer."""
    import contextlib
    from types import SimpleNamespace

    from sg100_teleop.control import teleop_arming
    from sg100_teleop.sim import run_avp_arm_hand_sim as runner
    from sg100_teleop.tests.test_avp_feature_extractor import build_straight_hand

    # C, wrist-only bend, gradual forearm turn, loss, reacquisition at -80°.
    frames = [0] * 12 + list(range(1, 21)) + [20] * 9 + [None] + [-80] * 12
    jump_start = len(frames)
    frames += [-80] * 6
    start = 1_000_000_000
    goals = []

    class View:
        i = -1

        def is_running(self):
            self.i += 1
            if self.i == 1:
                self.key(ord("C"))
            return self.i < len(frames)

        def sync(self):
            pass

    view = View()

    def viewer(*args, key_callback):
        view.key = key_callback
        return contextlib.nullcontext(view)

    def now_ns():
        return start + DT_NS * view.i

    def latest():
        angle = frames[view.i]
        hand = build_straight_hand()
        hand[0, :3, :3] = rot("z", min(view.i, 10) * 3)
        hand[25, :3, :3] = rot("z", angle or 0)
        hand[26, 2, 3] = -.25
        return SimpleNamespace(frame_sequence=view.i, right_hand_valid=angle is not None,
                               received_monotonic_ns=now_ns(), right=hand)

    def capture(candidate, previous):
        goals.append(candidate.copy())
        return process(candidate, previous)

    # Simulate three discontinuous position IK results, then ordinary
    # frames. No further motion is allowed without a fresh C.
    solve = runner.RM65IKSolver.solve

    def inject_jump(solver, *args, **kwargs):
        q, result = solve(solver, *args, **kwargs)
        if jump_start <= view.i < jump_start + 3:
            q[0] += .4
        return q, result

    monkeypatch.setattr(runner.RM65IKSolver, "solve", inject_jump)
    gate = runner.IKContinuityGate()
    process = gate.process
    monkeypatch.setattr(gate, "process", capture)
    monkeypatch.setattr(runner, "IKContinuityGate", lambda: gate)
    clock = SimpleNamespace(monotonic_ns=now_ns, perf_counter=lambda: now_ns() / 1e9,
                            sleep=lambda _: None)
    monkeypatch.setattr(runner, "time", clock)
    monkeypatch.setattr(teleop_arming, "time", clock)
    monkeypatch.setattr(runner, "compute_startup_arm_q", lambda *args: runner.REAL_STARTUP_ARM_Q_RAD.copy())
    monkeypatch.setattr(runner.mujoco.viewer, "launch_passive", viewer)
    monkeypatch.setattr(runner, "VisionProStreamer", lambda **kw: SimpleNamespace(
        configure_mujoco=lambda **kw: None, start_webrtc=lambda: None,
        get_latest=latest, update_sim=lambda: None))
    runner.main(["--ip", "offline", "--wrist-roll-ik", "--verbose",
                 "--arm-backend", "sim", "--hand-backend", "sim",
                 "--recording-dir", str(tmp_path)])
    output = capsys.readouterr().out
    assert output.count("Tracking frame rejected") == 3
    assert "Repeated IK jump" in output
    assert gate.total_dropped_frames == 3 and gate.total_holds == 1
    assert len(goals) == jump_start - 4 + 3, output  # initial frame, C, calibration, loss
    q6 = np.degrees(np.asarray(goals)[:, 5] - goals[0][5])
    np.testing.assert_allclose(q6[:10], 0, atol=1e-9)
    np.testing.assert_allclose(q6[-16:], 20, atol=1e-9)
