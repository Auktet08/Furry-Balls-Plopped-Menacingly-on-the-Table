import numpy as np
import pytest

from bouncer.bounce.config import RunConfig
from bouncer.bounce.sim import impact

R_BALL = 0.020
STILL = dict(paddle_v=np.zeros(3), paddle_w=np.zeros(3))
UP = np.eye(3)                       # paddle frame = world frame: face normal is +z


def hit(p, v, e_n=0.85, e_t=1.0, rc=None, paddle_v=np.zeros(3), paddle_w=np.zeros(3)):
    return impact.collide(np.array(p, float), np.array(v, float), np.zeros(3), UP, paddle_v, paddle_w,
                          rc=rc, r_ball=R_BALL, paddle_radius=0.075, e_n=e_n, e_t=e_t)


def test_straight_down_on_still_flat_paddle():
    p, v, info = hit([0, 0, R_BALL - 1e-4], [0, 0, -2.0])
    np.testing.assert_allclose(v, [0, 0, 1.7], atol=1e-9)
    assert p[2] == pytest.approx(R_BALL)          # pushed back out onto the surface


def test_paddle_moving_up_adds_its_velocity():
    _, v, _ = hit([0, 0, R_BALL - 1e-4], [0, 0, -2.4], paddle_v=np.array([0, 0, 0.5]))
    assert v[2] == pytest.approx(0.85 * 2.9 + 0.5, abs=1e-9)
    assert v[2] == pytest.approx(2.965, abs=1e-9)


def test_separating_ball_is_left_alone():
    assert hit([0, 0, R_BALL - 1e-4], [0, 0, 0.3]) is None
    # moving down, but slower than a paddle that is also moving down: still separating
    assert hit([0, 0, R_BALL - 1e-4], [0, 0, -0.2], paddle_v=np.array([0, 0, -0.5])) is None


def test_no_contact_above_surface_or_off_the_rim():
    assert hit([0, 0, R_BALL + 1e-3], [0, 0, -2.0]) is None
    assert hit([0.10, 0, R_BALL - 1e-4], [0, 0, -2.0]) is None


@pytest.mark.parametrize("e_t", [1.0, 0.6])
def test_oblique_impact_tangential_restitution(e_t):
    _, v, _ = hit([0, 0, R_BALL - 1e-4], [0.4, -0.2, -2.0], e_t=e_t)
    np.testing.assert_allclose(v, [0.4 * e_t, -0.2 * e_t, 1.7], atol=1e-9)


def test_tangential_relative_to_moving_paddle():
    _, v, _ = hit([0, 0, R_BALL - 1e-4], [0.4, 0, -2.0], e_t=0.6, paddle_v=np.array([0.1, 0, 0]))
    assert v[0] == pytest.approx(0.1 + 0.6 * 0.3, abs=1e-9)


def test_spherical_cap_tilts_normal_toward_centre():
    rc = 1.0
    x = 0.050
    z_surf = impact.surface_height(x, rc)
    n = impact.surface_normal(np.array([x, 0.0]), rc)
    assert np.arctan2(-n[0], n[2]) == pytest.approx(np.arcsin(x / rc), abs=1e-9)    # ~0.05 rad, toward -x
    assert np.arcsin(x / rc) == pytest.approx(0.05, abs=1e-3)
    # ball centre sits r_ball along the normal from the contact point, slightly inside
    pc = np.array([x, 0, z_surf]) + n * (R_BALL - 1e-4)
    _, v, info = hit(pc, [0, 0, -2.0], rc=rc)
    assert v[0] < 0                               # sent back toward the centre
    assert info["contact"][0] == pytest.approx(x, abs=2e-4)


def test_paddle_rotation_adds_contact_point_velocity():
    # paddle spinning about y at 1 rad/s: a point at x = +0.05 moves down at 0.05 m/s
    _, v, _ = hit([0.05, 0, R_BALL - 1e-4], [0, 0, -2.0], paddle_w=np.array([0, 1.0, 0]))
    v_c = -0.05
    assert v[2] == pytest.approx(v_c + 0.85 * (2.0 + v_c), abs=1e-9)


def test_drag_force_opposes_velocity():
    f = impact.drag_force(np.array([0, 0, -3.0]), cd=0.47, rho=1.2, r_ball=R_BALL)
    k = 0.5 * 1.2 * 0.47 * np.pi * R_BALL ** 2
    np.testing.assert_allclose(f, [0, 0, k * 9.0], atol=1e-12)


def test_config_json_round_trip(tmp_path):
    c = RunConfig()
    c.physics.e_n = 0.77
    c.physics.paddle_rc = 1.0
    c.control.mirror.tau_lag = 0.055
    c.control.guard.qd_max = [1.0] * 6
    path = tmp_path / "cfg.json"
    c.save(path)
    assert RunConfig.load(path) == c
