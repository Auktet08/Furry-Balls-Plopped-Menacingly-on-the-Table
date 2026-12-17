"""LateralTiltController: the follow box, level first bounces, reflection tilt, drift integral, slews, freeze."""

import math

import numpy as np
import pytest

from bouncer.bounce.config import LateralConfig
from bouncer.bounce.control.lateral import LateralTiltController, drift_to_tilt, reflection_tilt
from bouncer.geometry import normal_from_roll_pitch

XY_NOM = np.array([0.0, 0.40])
V_OUT = 2.21


def ctrl(**kw):
    return LateralTiltController(LateralConfig(**kw), XY_NOM)


def test_follow_box_clamps_the_xy_target():
    c = ctrl()
    c.commit_at_apex(0, [0.02, 0.41, 0.27], [0, 0, -2.2], V_OUT)
    np.testing.assert_allclose(c.xy_target, [0.02, 0.41])
    c.commit_at_apex(0, [0.20, 0.40, 0.27], [0, 0, -2.2], V_OUT)
    np.testing.assert_allclose(c.xy_target, [0.055, 0.40])


def test_first_bounces_stay_level_even_with_sideways_speed():
    c = ctrl(level_through_bounce=1)
    for idx in (0, 1):
        c.commit_at_apex(idx, [0, 0.40, 0.27], [0.3, 0.0, -2.2], V_OUT)
        np.testing.assert_allclose(c.tilt_target, [0, 0])
    c.commit_at_apex(2, [0, 0.40, 0.27], [0.3, 0.0, -2.2], V_OUT)
    assert c.tilt_target[1] < 0                     # pitch < 0: normal tipped toward -x against v_x > 0


def test_reflection_tilt_sends_the_ball_straight_up():
    v_in = np.array([0.2, -0.1, -2.2])
    speed = np.linalg.norm(v_in)                    # e = 1 off a still face keeps the speed, so ask for that
    n = normal_from_roll_pitch(*reflection_tilt(v_in, speed))
    v_out = v_in - 2 * (v_in @ n) * n
    assert abs(v_out[0]) < 1e-9 and abs(v_out[1]) < 1e-9


def test_drift_integral_pushes_back_against_the_drift():
    c = ctrl(drift_gain=0.15)
    vertical = [0, 0, -2.2]
    c.commit_at_apex(2, [0.000, 0.40, 0.27], vertical, V_OUT)
    c.commit_at_apex(3, [0.010, 0.40, 0.27], vertical, V_OUT)          # drifted +1 cm in x
    np.testing.assert_allclose(c.drift_integral, 0.15 * drift_to_tilt([0.01, 0.0]))
    assert normal_from_roll_pitch(*c.tilt_target)[0] < 0                # normal toward -x


def test_tilt_is_clamped_per_axis():
    c = ctrl()
    c.commit_at_apex(2, [0, 0.40, 0.27], [2.0, -2.0, -2.2], V_OUT)
    assert np.all(np.abs(c.tilt_target) <= math.radians(6.0) + 1e-12)


def test_step_slews_at_the_set_rates_and_freezes_before_impact():
    c = ctrl()
    c.commit_at_apex(2, [0.05, 0.40, 0.27], [0.5, 0.0, -2.2], V_OUT)
    dt = 0.004
    xy, tilt = c.step(0.0, dt, t_impact=1.0)
    assert np.linalg.norm(xy - XY_NOM) == pytest.approx(0.25 * dt)
    assert np.linalg.norm(tilt) == pytest.approx(math.radians(20) * dt)
    frozen_xy, frozen_tilt = xy.copy(), tilt.copy()
    xy, tilt = c.step(0.95, dt, t_impact=1.0)                            # 50 ms before impact: frozen
    np.testing.assert_array_equal(xy, frozen_xy)
    np.testing.assert_array_equal(tilt, frozen_tilt)


def test_reset_returns_to_nominal():
    c = ctrl()
    c.commit_at_apex(2, [0.05, 0.40, 0.27], [0.5, 0.0, -2.2], V_OUT)
    c.step(0.0, 0.004, None)
    c.reset()
    np.testing.assert_array_equal(c.xy_cmd, XY_NOM)
    np.testing.assert_array_equal(c.tilt_cmd, [0, 0])
    assert c.prev_impact_xy is None

