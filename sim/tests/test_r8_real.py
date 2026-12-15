import numpy as np
import pytest

from sim import r8_real
from sim.config import PhysicsConfig

G = 9.81


def arc(v0=2.0, z0=0.30, dt=1 / 120, g=G):
    T = np.arange(0.0, 2 * v0 / g + 0.02, dt)
    P = np.stack([0.1 + 0.05 * T, -0.02 * T, z0 + v0 * T - 0.5 * g * T * T], 1)
    return T, P


def test_on_an_exact_fixed_g_arc_the_truth_and_the_prediction_agree():
    T, P = arc()
    t_down = 2 * 2.0 / G                                    # back down to the launch height
    for g_free in (True, False):
        t, xy = r8_real.at_height(T, P, 0.30, g_free)
        assert t == pytest.approx(t_down, abs=1e-9) and xy == pytest.approx([0.1 + 0.05 * t_down, -0.02 * t_down])
    t, xy = r8_real.predict(T, P, 0.30, t_down - 0.084)
    assert t == pytest.approx(t_down, abs=1e-9)


def test_a_lower_apparent_gravity_makes_the_fixed_g_prediction_early():
    T, P = arc(g=9.45)                                      # what the tracker's arcs fit (sim/README.md)
    t_true, _ = r8_real.at_height(T, P, 0.30, g_free=True)
    early, _ = r8_real.predict(T, P, 0.30, t_true - 0.084)
    matched, _ = r8_real.predict(T, P, 0.30, t_true - 0.084, g=9.45)
    assert early < t_true - 0.002 and matched == pytest.approx(t_true, abs=1e-9)


def test_a_twin_flight_is_seen_through_the_camera_and_comes_down_where_the_drag_sim_does():
    fl = {"p_rel": np.array([0.0, 0.0, 0.32]), "v_rel": np.array([0.1, 0.0, 2.0]), "z_hit": 0.30, "t_rel": 0.0,
          "t_true": 0.42}
    T, P, t_true, xy_true = r8_real.twin(fl, PhysicsConfig(), np.random.default_rng(0))
    assert 0.38 < t_true < 2 * 2.0 / G + 0.005               # drag brings it down a little early
    assert T.min() >= 0.084 - 0.002                          # hidden just after the contact at the launch
    assert len(T) > 20 and np.all(np.diff(T) > -0.01)
    assert abs(P[:, 2].max() - (0.32 + 2.0 ** 2 / (2 * G))) < 0.02
