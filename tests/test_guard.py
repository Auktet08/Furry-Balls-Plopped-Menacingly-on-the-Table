"""PoseGuard on the Lite 6 model: box and tilt clamps, IK, unsafe configurations, joint clamps."""

import math

import numpy as np
import pytest

from bouncer import scene
from bouncer.bounce.config import ControlConfig, PhysicsConfig
from bouncer.bounce.paddle import guard_limits
from bouncer.config import GuardConfig
from bouncer.geometry import PaddlePose, Pose
from bouncer.robot.guard import GuardFlag, GuardLimits, PoseGuard

CFG = ControlConfig()
LIMITS = guard_limits(GuardConfig(), CFG.face_nominal)      # the bounce task's: a box round the face, tilt from +z
DT = CFG.dt
YAW = math.radians(CFG.handle_heading_deg)


@pytest.fixture(scope="module")
def arm():
    return scene.Arm(scene.model_for(PhysicsConfig()))


@pytest.fixture
def guard(arm):
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    return PoseGuard(GuardConfig(), arm, LIMITS, q0)


def park(dz=0.0, dx=0.0, roll=0.0, pitch=0.0):
    x, y, z = CFG.face_nominal
    return PaddlePose(x + dx, y, z + dz, roll, pitch, YAW)


def settle(guard, pose, ticks=400):
    for _ in range(ticks):
        r = guard.guard(pose, DT)
    return r


def test_park_pose_streams_unchanged(guard, arm):
    q0 = guard.q_cmd.copy()
    r = guard.guard(park(), DT)
    assert r.flags == GuardFlag.OK
    np.testing.assert_allclose(r.q_cmd, q0, atol=1e-6)


def test_small_move_reaches_the_pose(guard, arm):
    r = settle(guard, park(dz=0.02, dx=0.01, pitch=0.03))
    p, R = arm.fk(r.q_cmd)
    np.testing.assert_allclose(p, park(dz=0.02, dx=0.01).position, atol=1e-5)
    np.testing.assert_allclose(R[:, 2], park(pitch=0.03).normal, atol=1e-5)


def test_pose_outside_the_box_is_clamped_and_flagged(guard):
    r = guard.guard(park(dz=0.5), DT)
    assert r.flags & GuardFlag.CLAMPED_TO_BOX
    assert r.pose.z == pytest.approx(CFG.face_nominal[2] + GuardConfig().box_above)


def test_overtilted_pose_is_clamped_to_the_guard_limit(guard):
    r = guard.guard(park(pitch=math.radians(30)), DT)
    assert r.flags & GuardFlag.CLAMPED_TILT
    assert math.degrees(math.acos(r.pose.normal[2])) == pytest.approx(GuardConfig().tilt_max_deg, abs=1e-6)


def test_near_singular_solution_holds_position(guard, arm, monkeypatch):
    q_held = guard.q_cmd.copy()
    singular = q_held.copy()
    singular[4] = math.radians(2)                    # wrist almost straight
    monkeypatch.setattr(guard, "solve_ik", lambda pose: (singular, True))
    r = guard.guard(park(dz=0.01), DT)
    assert r.flags & GuardFlag.NEAR_SINGULARITY
    np.testing.assert_allclose(r.q_cmd, q_held)


def test_failed_ik_holds_position(guard, monkeypatch):
    q_held = guard.q_cmd.copy()
    monkeypatch.setattr(guard, "solve_ik", lambda pose: (q_held + 1.0, False))
    r = guard.guard(park(dz=0.01), DT)
    assert r.flags & GuardFlag.IK_FAILED
    np.testing.assert_allclose(r.q_cmd, q_held)


def test_joint_clamps_bound_speed_and_acceleration(guard):
    cfg = GuardConfig()
    prev_qd = guard.qd_cmd.copy()
    r = guard.guard(park(dz=0.08), DT)              # 8 cm in one tick: far beyond either limit
    assert r.flags & GuardFlag.ACCEL_CLAMPED
    assert np.all(np.abs(r.qd_cmd - prev_qd) <= cfg.qdd_max * DT + 1e-12)
    assert np.all(np.abs(r.qd_cmd) <= np.asarray(cfg.qd_max) + 1e-12)


def test_rate_limiter_overshoots_a_far_target_and_braking_does_not(arm):
    """A 6 cm jump of the target: the plain rate limiter runs past it; both braking limiters land on it."""
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    peaks = {}
    for limiter in ("rate", "braking", "braking_acc"):
        g = PoseGuard(GuardConfig(joint_limiter=limiter), arm, LIMITS, q0)
        target = park(dz=0.06)
        q_goal = g.solve_ik(target)[0]
        travel = [np.abs(g.guard(target, DT).q_cmd - q0) for _ in range(150)]
        moving = np.abs(q_goal - q0) > 1e-3                            # joints that travel more than 0.06 deg
        peaks[limiter] = np.max(np.array(travel)[:, moving] / np.abs(q_goal - q0)[moving])
        if limiter != "rate":
            np.testing.assert_allclose(g.q_cmd, q_goal, atol=1e-6)     # lands on it within 0.6 s
    assert peaks["rate"] > 1.2                                         # >20% past the target on some joint
    assert peaks["braking"] < 1.005 and peaks["braking_acc"] < 1.005   # never past it (the IK target itself shifts
                                                                       # by ~0.02% as its seed moves)


def test_braking_acc_follows_a_stroke_beyond_the_limit_most_closely(arm):
    """A 2 cm, 3 Hz vertical stroke asks ~27 rad/s^2 of joint 2, above the 20 allowed: no limiter can follow it
    exactly. "braking" counts on deceleration the reversing target leaves it without, and swings wide; "braking_acc"
    allows for the target's own acceleration and stays closest (measured: rate 17.5, braking 6.6, braking_acc 3.7
    deg at worst once settled)."""
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    x, y, z = CFG.face_nominal
    worst = {}
    for limiter in ("rate", "braking", "braking_acc"):
        g = PoseGuard(GuardConfig(joint_limiter=limiter), arm, LIMITS, q0)
        errors = []
        for k in range(int(3.0 / DT)):
            t = k * DT
            pose = PaddlePose(x, y, z + 0.02 * math.sin(2 * math.pi * 3.0 * t) * min(1.0, t / 0.5), 0.0, 0.0, YAW)
            q_ik = g.solve_ik(pose)[0]
            r = g.guard(pose, DT)
            if t > 1.5:
                errors.append(np.max(np.abs(r.q_cmd - q_ik)))
        worst[limiter] = math.degrees(max(errors))
    assert worst["braking_acc"] < 0.7 * worst["braking"] < 0.7 * worst["rate"]


@pytest.mark.parametrize("limiter", ["rate", "braking", "braking_acc"])
def test_rejected_ik_while_moving_brakes_the_joints_to_a_stop(arm, limiter):
    """A held tick must stop the joints: the IK failing in the middle of a fast stroke may not leave them coasting
    (with "braking" they once did, at whatever speed they had, toward the region the IK had rejected)."""
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    g = PoseGuard(GuardConfig(joint_limiter=limiter), arm, LIMITS, q0)
    for k in range(40):                                                # a 0.3 m/s vertical stroke
        g.guard(park(dz=0.3 * k * DT), DT)
    qd_moving = np.max(np.abs(g.qd_cmd))
    assert qd_moving > 0.5                                             # rad/s: well under way
    g.solve_ik = lambda pose: (g.q_cmd + 1.0, False)
    ticks_to_stop = math.ceil(qd_moving / (GuardConfig().qdd_max * DT)) + 1
    for _ in range(ticks_to_stop):
        r = g.guard(park(dz=0.15), DT)
        assert r.flags & GuardFlag.IK_FAILED
    np.testing.assert_allclose(g.qd_cmd, 0.0, atol=1e-9)
    q_stopped = g.q_cmd.copy()
    for _ in range(50):                                                # and it stays put
        g.guard(park(dz=0.15), DT)
    np.testing.assert_allclose(g.q_cmd, q_stopped, atol=1e-12)


def test_an_unknown_limiter_name_is_refused(arm):
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    with pytest.raises(ValueError, match="joint_limiter = 'in_step'"):
        PoseGuard(GuardConfig(joint_limiter="in_step"), arm, LIMITS, q0)


# -- any task's pose and limits ---------------------------------------------------------------------------------------
def test_a_pose_and_the_same_paddle_pose_get_the_same_joint_targets(arm):
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    paddle, general = PoseGuard(GuardConfig(), arm, LIMITS, q0), PoseGuard(GuardConfig(), arm, LIMITS, q0)
    for k in range(60):
        pose = park(dz=0.0004 * k, roll=0.002 * k, pitch=-0.001 * k)
        a, b = paddle.guard(pose, DT), general.guard(pose.to_pose(), DT)
        np.testing.assert_allclose(b.q_cmd, a.q_cmd, atol=1e-9)
        assert a.flags == b.flags and isinstance(b.pose, Pose)


def test_a_clamped_pose_comes_back_as_the_type_sent(guard):
    far = park(dz=1.0, roll=0.5)
    r_paddle = guard.clamp_pose(far)
    r_general = guard.clamp_pose(far.to_pose())
    assert isinstance(r_paddle[0], PaddlePose) and isinstance(r_general[0], Pose)
    assert r_paddle[1] == r_general[1] == GuardFlag.CLAMPED_TO_BOX | GuardFlag.CLAMPED_TILT
    np.testing.assert_allclose(r_general[0].position, r_paddle[0].position)
    np.testing.assert_allclose(r_general[0].tool_axis, r_paddle[0].normal, atol=1e-12)


def test_limits_for_a_tool_pointing_down(arm):
    """A gripper's limits: its axis within 20 deg of -z. Pointing straight down passes; tipped 30 deg it is turned
    back to 20 deg, about the same horizontal direction, and the position is kept."""
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    down = GuardLimits(box_lo=(-0.3, 0.1, 0.0), box_hi=(0.3, 0.5, 0.4), axis=(0, 0, -1), max_tilt_deg=20.0)
    g = PoseGuard(GuardConfig(), arm, down, q0)
    p = [0.0, 0.3, 0.2]
    straight = Pose.from_axes(p, [0, 0, -1], [1, 0, 0])
    assert g.clamp_pose(straight)[1] == GuardFlag.OK
    t = math.radians(30)
    tipped = Pose.from_axes(p, [math.sin(t), 0, -math.cos(t)], [0, 1, 0])
    clamped, flags = g.clamp_pose(tipped)
    assert flags == GuardFlag.CLAMPED_TILT
    np.testing.assert_allclose(clamped.tool_axis, [math.sin(math.radians(20)), 0, -math.cos(math.radians(20))],
                               atol=1e-12)
    np.testing.assert_allclose(clamped.position, p)
    np.testing.assert_allclose(clamped.heading, tipped.heading, atol=1e-12)    # turned about y: x unchanged


def test_a_tool_axis_opposite_the_reference_is_turned_back_toward_its_heading(arm):
    q0 = scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)
    g = PoseGuard(GuardConfig(), arm, GuardLimits((-1, -1, -1), (1, 1, 1), axis=(0, 0, 1), max_tilt_deg=10.0), q0)
    clamped, flags = g.clamp_pose(Pose.from_axes([0, 0.3, 0.2], [0, 0, -1], [1, 0, 0]))
    assert flags == GuardFlag.CLAMPED_TILT and np.all(np.isfinite(clamped.rotation))
    t = math.radians(10)
    np.testing.assert_allclose(clamped.tool_axis, [math.sin(t), 0, math.cos(t)], atol=1e-12)


def test_limits_refuse_a_box_inside_out_and_a_zero_axis():
    with pytest.raises(ValueError, match="not a box"):
        GuardLimits(box_lo=(0, 0, 0.5), box_hi=(1, 1, 0.4))
    with pytest.raises(ValueError, match="not a direction"):
        GuardLimits(box_lo=(0, 0, 0), box_hi=(1, 1, 1), axis=(0, 0, 0))
