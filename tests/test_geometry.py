import math

import numpy as np
import pytest

from bouncer.bounce.control.ballistics import fit_arc, fit_rms, steady_bounce
from bouncer.geometry import (
    PaddlePose,
    Pose,
    clip_norm,
    move_toward,
    normal_from_roll_pitch,
    roll_pitch_from_normal,
    smoothstep,
    tilt_angle,
    tilt_matrix,
)

# ---- geometry -------------------------------------------------------------------------------------------------------

def test_pose_from_axes_is_a_right_handed_frame_with_x_across_the_tool_axis():
    pose = Pose.from_axes([0.1, 0.4, 0.2], [0.2, -0.1, 1.0], [1.0, 0.5, 0.3])
    R = pose.rotation
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)
    np.testing.assert_allclose(pose.tool_axis, np.array([0.2, -0.1, 1.0]) / np.linalg.norm([0.2, -0.1, 1.0]))
    assert pose.heading @ pose.tool_axis == pytest.approx(0.0, abs=1e-12)
    assert pose.heading @ [1.0, 0.5, 0.3] > 0
    with pytest.raises(ValueError, match="parallel"):
        Pose.from_axes([0, 0, 0], [0, 0, 1], [0, 0, 2])


def test_pose_is_read_only_and_checks_its_shapes():
    pose = Pose([0, 0, 0], np.eye(3))
    with pytest.raises(ValueError):
        pose.position[0] = 1.0
    with pytest.raises(ValueError, match="shape"):
        Pose([0, 0], np.eye(3))


@pytest.mark.parametrize("n", [[0.3, 0.1, 1.0], [0.0, 0.0, -1.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
def test_with_tool_axis_turns_only_the_tool_axis_and_keeps_the_frame_rigid(n):
    pose = Pose.from_axes([0.1, 0.2, 0.3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
    turned = pose.with_tool_axis(n)
    np.testing.assert_allclose(turned.tool_axis, np.array(n) / np.linalg.norm(n), atol=1e-12)
    np.testing.assert_allclose(turned.rotation.T @ turned.rotation, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(turned.position, pose.position)
    np.testing.assert_allclose(turned.as_matrix()[:3, :3], turned.rotation)


def test_a_paddle_pose_offers_what_the_guard_reads_and_converts_to_a_pose():
    pp = PaddlePose(0.1, 0.4, 0.25, 0.05, -0.08, 1.2)
    np.testing.assert_array_equal(pp.tool_axis, pp.normal)
    np.testing.assert_array_equal(pp.heading, pp.handle_direction)
    pose = pp.to_pose()
    np.testing.assert_allclose(pose.position, pp.position)
    np.testing.assert_allclose(pose.tool_axis, pp.normal, atol=1e-12)
    h = pp.handle_direction - (pp.handle_direction @ pp.normal) * pp.normal
    np.testing.assert_allclose(pose.heading, h / np.linalg.norm(h), atol=1e-12)
    n = normal_from_roll_pitch(-0.02, 0.07)
    np.testing.assert_allclose(pp.with_tool_axis(n).normal, n, atol=1e-12)
    assert pp.with_tool_axis(n).yaw == pp.yaw


def test_positive_pitch_tips_the_normal_toward_plus_x_and_positive_roll_toward_minus_y():
    assert normal_from_roll_pitch(0.0, 0.1)[0] > 0
    assert normal_from_roll_pitch(0.1, 0.0)[1] < 0


@pytest.mark.parametrize("roll,pitch", [(0.0, 0.0), (0.1, -0.05), (-0.08, 0.1), (0.3, 0.2)])
def test_roll_pitch_round_trip(roll, pitch):
    r, p = roll_pitch_from_normal(normal_from_roll_pitch(roll, pitch))
    assert (r, p) == pytest.approx((roll, pitch), abs=1e-12)


def test_tilt_matrix_tips_z_to_the_same_normal():
    R = tilt_matrix([3.0, -2.0])
    np.testing.assert_allclose(R @ [0, 0, 1], normal_from_roll_pitch(math.radians(3), math.radians(-2)), atol=1e-12)


def test_paddle_pose_round_trip_and_handle_direction():
    pose = PaddlePose(0.1, 0.4, 0.25, 0.01, -0.02, math.radians(45))
    assert PaddlePose.from_array(pose.as_array()) == pose
    np.testing.assert_allclose(pose.handle_direction, [math.sqrt(0.5), math.sqrt(0.5), 0], atol=1e-12)
    assert tilt_angle(pose.normal) == pytest.approx(math.hypot(0.01, 0.02), rel=1e-3)


def test_clip_norm_and_move_toward_limit_the_vector_length():
    np.testing.assert_allclose(clip_norm([3.0, 4.0], 1.0), [0.6, 0.8])
    np.testing.assert_allclose(clip_norm([0.3, 0.4], 1.0), [0.3, 0.4])
    np.testing.assert_allclose(move_toward([0, 0], [3, 4], 1.0), [0.6, 0.8])
    np.testing.assert_allclose(move_toward([0, 0], [0.3, 0.4], 1.0), [0.3, 0.4])


def test_smoothstep_ends_flat_at_zero_and_one():
    assert smoothstep(-1) == 0 and smoothstep(0) == 0 and smoothstep(1) == 1 and smoothstep(2) == 1
    assert smoothstep(0.5) == pytest.approx(0.5)


# ---- ballistics -----------------------------------------------------------------------------------------------------

def arc_points(p0, v0, times, g=9.81, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    times = np.asarray(times)
    P = np.array([[p0[0] + v0[0] * t, p0[1] + v0[1] * t, p0[2] + v0[2] * t - 0.5 * g * t * t] for t in times])
    return P + rng.normal(0, noise, P.shape)


def test_fit_arc_recovers_a_clean_flight_exactly():
    T = np.arange(6) / 120
    P = arc_points([0.01, 0.40, 0.50], [0.1, -0.2, 1.5], T)
    arc = fit_arc(T, P, 9.81)
    np.testing.assert_allclose(arc.position(0.0), [0.01, 0.40, 0.50], atol=1e-12)
    np.testing.assert_allclose(arc.velocity(0.0), [0.1, -0.2, 1.5], atol=1e-10)
    assert fit_rms(arc, T, P) < 1e-12


def test_arc_apex_and_crossings():
    arc = fit_arc(np.arange(5) / 120, arc_points([0, 0, 0.27], [0, 0, 2.0], np.arange(5) / 120), 9.81)
    assert arc.apex_time() == pytest.approx(2.0 / 9.81)
    assert arc.apex_z() == pytest.approx(0.27 + 4.0 / (2 * 9.81))
    t_down = arc.descending_crossing(0.27)
    assert t_down == pytest.approx(2 * 2.0 / 9.81)
    assert arc.ascending_crossing(0.27) == pytest.approx(0.0, abs=1e-12)
    assert arc.descending_crossing(1.0) is None                 # apex below the plane


def test_fit_with_camera_noise_predicts_the_crossing_within_a_few_ms():
    T = np.arange(12) / 120
    P = arc_points([0, 0.4, 0.50], [0.05, 0, 0.0], T, noise=0.001, seed=3)
    arc = fit_arc(T, P, 9.81)
    t_true = math.sqrt(2 * (0.50 - 0.27) / 9.81)
    assert arc.descending_crossing(0.27) == pytest.approx(t_true, abs=0.004)


def test_steady_bounce_alpha_matches_the_design_value_and_the_no_drag_limit():
    assert steady_bounce(0.25, 0.85).alpha == pytest.approx(0.0991, abs=2e-4)          # MirrorConfig.alpha_0
    assert steady_bounce(0.25, 0.85, cd=0.0).alpha == pytest.approx((1 - 0.85) / 1.85, rel=1e-9)
    sb = steady_bounce(0.25, 0.85)
    assert sb.v_in < sb.v_out                                                          # drag takes some speed
