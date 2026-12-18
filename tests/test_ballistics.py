"""The ball model with drag (bouncer/bounce/control/ballistics.py, "Flight with drag"): the closed form against a
numerical integration, DragArc and its fit, and the mirror's VerticalFlight built on it. (The fixed-g Arc and the
steady bounce are tested in test_geometry.py.)"""

import math

import numpy as np
import pytest

from bouncer.bounce.config import ControlConfig, MirrorConfig, PredictorConfig
from bouncer.bounce.control.ballistics import (
    Arc,
    DragArc,
    drag_per_mass,
    drop_below_apex,
    fall_speed,
    fall_time,
    fit_arc,
    fit_drag_arc,
    launch_apex,
    launch_speed,
    time_from_apex,
    time_to_apex,
    vertical_flight,
)
from bouncer.bounce.control.mirror import MirrorLaw, VerticalFlight
from bouncer.bounce.control.predictor import BallPredictor

G = 9.81
KD = drag_per_mass(0.47, 1.2, 0.020, 0.0027)      # the sim's ball, ~0.131 /m
CONTACT = 0.27
RATE = 120.0


def integrate(p0, v0, duration, g=G, kd=KD, dt=1e-4):
    """The full 3D flight with drag on the total speed (RK4): times, positions."""
    def f(y):
        v = y[3:]
        return np.concatenate([v, [0.0, 0.0, -g] - kd * np.linalg.norm(v) * v])
    y = np.concatenate([p0, v0]).astype(float)
    T, P = [0.0], [y[:3].copy()]
    for i in range(int(round(duration / dt))):
        k1 = f(y)
        k2 = f(y + 0.5 * dt * k1)
        k3 = f(y + 0.5 * dt * k2)
        k4 = f(y + dt * k3)
        y = y + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        T.append((i + 1) * dt)
        P.append(y[:3].copy())
    return np.array(T), np.array(P)


def crossing(T, P, z):
    """The descending crossing of height z in an integrated flight (linear between samples)."""
    i = np.nonzero((P[1:, 2] <= z) & (P[:-1, 2] > z))[0][0]
    w = (P[i, 2] - z) / (P[i, 2] - P[i + 1, 2])
    return T[i] + w * (T[i + 1] - T[i]), P[i] + w * (P[i + 1] - P[i])


def camera(T, P, t_from, t_to):
    """The integrated flight's points at the camera rate over [t_from, t_to]."""
    times = np.arange(t_from, t_to, 1 / RATE)
    idx = np.round(times / (T[1] - T[0])).astype(int)
    return T[idx], P[idx]


# ---- the closed form ------------------------------------------------------------------------------------------------

def test_the_closed_form_matches_a_numerical_vertical_flight():
    v0 = launch_speed(0.25, G, KD)
    apex, v_back, flight = vertical_flight(v0, G, KD)                 # RK4 at 0.1 ms
    assert apex == pytest.approx(0.25, abs=1e-6)
    assert launch_apex(v0, G, KD) == pytest.approx(0.25, abs=1e-12)
    assert fall_speed(0.25, G, KD) == pytest.approx(v_back, abs=1e-5)
    assert time_to_apex(0.25, G, KD) + time_from_apex(0.25, G, KD) == pytest.approx(flight, abs=1e-5)
    assert time_from_apex(0.25, G, KD) == pytest.approx(fall_time(0.25, G, KD), abs=5e-6)   # fall_time: Euler


def test_with_little_drag_the_closed_form_is_the_parabola():
    for s in (-0.2, -0.05, 0.0, 0.1, 0.3):
        d, vz = drop_below_apex(s, G, 1e-6)
        assert d == pytest.approx(0.5 * G * s * s, rel=1e-5, abs=1e-12)
        assert vz == pytest.approx(-G * s, rel=1e-5, abs=1e-12)
    assert launch_apex(2.0, G, 0.0) == 2.0 * 2.0 / (2 * G) and launch_speed(0.25, G, 0.0) == math.sqrt(2 * G * 0.25)
    assert fall_speed(0.25, G, 0.0) == math.sqrt(2 * G * 0.25)


def test_drag_takes_speed_and_height():
    assert fall_speed(0.25, G, KD) < math.sqrt(2 * G * 0.25)
    assert launch_apex(2.2, G, KD) < 2.2 ** 2 / (2 * G)
    assert launch_speed(0.25, G, KD) > math.sqrt(2 * G * 0.25)


def test_drag_arc_crossings_velocity_and_apex_agree_with_its_height():
    arc = DragArc(0.0, np.array([0.0, 0.4]), np.array([0.05, -0.02]), 0.2, CONTACT + 0.25, G, KD)
    t_down, t_up = arc.descending_crossing(CONTACT), arc.ascending_crossing(CONTACT)
    assert arc.z(t_down) == pytest.approx(CONTACT, abs=1e-12) and arc.z(t_up) == pytest.approx(CONTACT, abs=1e-12)
    assert t_up < arc.apex_time() < t_down
    assert arc.apex_z() == arc.z(arc.apex_time())
    for t in (0.05, 0.2, 0.35):
        h = 1e-6
        assert arc.vz(t) == pytest.approx((arc.z(t + h) - arc.z(t - h)) / (2 * h), abs=1e-6)
        np.testing.assert_allclose(arc.position(t)[:2], [0.05 * t, 0.4 - 0.02 * t])
    assert arc.descending_crossing(CONTACT + 0.3) is None


# ---- the fit --------------------------------------------------------------------------------------------------------

def test_the_drag_fit_recovers_its_own_flight_exactly():
    truth = DragArc(0.1, np.array([0.01, 0.4]), np.array([0.05, -0.03]), 0.25, 0.52, G, KD)
    T = np.arange(0.12, 0.40, 1 / RATE)
    P = np.array([truth.position(t) for t in T])
    arc = fit_drag_arc(T, P, G, KD)
    assert isinstance(arc, DragArc)
    assert arc.apex_time() == pytest.approx(0.25, abs=1e-9) and arc.apex_z() == pytest.approx(0.52, abs=1e-9)
    np.testing.assert_allclose(arc.position(0.45), truth.position(0.45), atol=1e-9)


@pytest.mark.parametrize("cut", [0.084, 0.139])     # the hidden half window; and with 55 ms of latency on top
def test_on_a_flight_with_drag_the_drag_fit_predicts_the_contact_the_fixed_g_fit_misses(cut):
    """A 25 cm bounce with drag on the total speed (sideways too), seen from 84 ms after its launch until `cut`
    before its next contact, as the camera sees it."""
    T, P = integrate([0.0, 0.4, CONTACT], [0.05, -0.03, launch_speed(0.25, G, KD)], 0.5)
    t_true, p_true = crossing(T, P, CONTACT)
    Tc, Pc = camera(T, P, 0.084, t_true - cut)
    drag, plain = fit_drag_arc(Tc, Pc, G, KD), fit_arc(Tc, Pc, G)
    assert drag.descending_crossing(CONTACT) == pytest.approx(t_true, abs=1e-4)
    assert plain.descending_crossing(CONTACT) - t_true < -0.0008                  # ~1 ms early
    t_hit = drag.descending_crossing(CONTACT)
    assert -drag.vz(t_hit) == pytest.approx(fall_speed(drag.apex_z() - CONTACT, G, KD), rel=1e-9)
    v_true = (P[np.searchsorted(T, t_true)] - P[np.searchsorted(T, t_true) - 1]) / (T[1] - T[0])
    assert drag.vz(t_true) == pytest.approx(v_true[2], abs=0.005)                 # plain: ~0.045 m/s too fast
    assert abs(plain.vz(t_true) - v_true[2]) > 0.03
    np.testing.assert_allclose(drag.position(t_true)[:2], p_true[:2], atol=0.001)


def test_the_predictor_fits_drag_arcs_when_told_and_fixed_g_arcs_otherwise():
    T, P = integrate([0.0, 0.4, CONTACT + 0.25], [0.0, 0.0, 0.0], 0.3)            # a drop from rest
    held = [(t, np.array([0.0, 0.4, CONTACT + 0.25])) for t in np.arange(-1.0, 0.0, 1 / RATE)]
    Tc, Pc = camera(T, P, 0.0, 0.15)
    t_true, _ = crossing(T, P, CONTACT)
    out = {}
    for drag in (0.0, KD):
        pred = BallPredictor(PredictorConfig(), CONTACT, G, drag)
        for t, p in held + list(zip(Tc, Pc)):
            pred.ingest_point(t, p)
        out[drag] = pred
    assert type(out[0.0].arc) is Arc and type(out[KD].arc) is DragArc
    assert out[KD].predict_flight().t_impact == pytest.approx(t_true, abs=2e-4)
    assert abs(out[0.0].predict_flight().t_impact - t_true) > abs(out[KD].predict_flight().t_impact - t_true)


# ---- the mirror's flights -------------------------------------------------------------------------------------------

def test_a_vertical_flight_from_a_drag_arc_is_that_arc_above_the_contact_height():
    arc = DragArc(0.0, np.array([0.0, 0.4]), np.zeros(2), 0.2, CONTACT + 0.25, G, KD)
    f = VerticalFlight.from_arc(arc, CONTACT, 0.1)
    assert f.kd == KD and f.apex_height == pytest.approx(0.25, abs=1e-12)
    assert f.t_hit == pytest.approx(arc.descending_crossing(CONTACT), abs=1e-12)
    assert f.t_launch == pytest.approx(arc.ascending_crossing(CONTACT), abs=1e-12)
    for t in (0.05, 0.2, 0.4):
        assert f.b(t) == pytest.approx(arc.z(t) - CONTACT, abs=1e-12)
        assert f.db(t) == pytest.approx(arc.vz(t), abs=1e-12)
    assert f.speed_at_contact == pytest.approx(-arc.vz(f.t_hit), abs=1e-9)


def test_a_vertical_flight_with_drag_from_any_state_finds_the_same_apex():
    """The same flight described mid-rise, at the apex and mid-fall."""
    arc = DragArc(0.0, np.zeros(2), np.zeros(2), 0.2, CONTACT + 0.25, G, KD)
    flights = [VerticalFlight(t, arc.z(t) - CONTACT, arc.vz(t), G, 0.1, KD) for t in (0.05, 0.2, 0.33)]
    for f in flights:
        assert f.apex_height == pytest.approx(0.25, abs=1e-9)
        assert f.t_hit == pytest.approx(arc.descending_crossing(CONTACT), abs=1e-9)
        assert f.b(0.4) == pytest.approx(arc.z(0.4) - CONTACT, abs=1e-9)


def test_the_predicted_rebound_with_drag_climbs_less_than_without():
    m = MirrorLaw(MirrorConfig(), 0.25)
    plain = VerticalFlight(0.0, 0.25, 0.0, G, 0.1)
    drag = VerticalFlight(0.0, 0.25, 0.0, G, 0.1, KD)
    r_plain, r_drag = m._rebound(plain), m._rebound(drag)
    assert r_drag.kd == KD and r_plain.kd == 0.0
    assert r_drag.apex_height < r_plain.apex_height                 # it comes in slower and climbs against drag
    v_out = (0.85 + 1.85 * 0.1) * fall_speed(0.25, G, KD)
    assert r_drag.apex_height == pytest.approx(launch_apex(v_out, G, KD), abs=1e-9)
    assert r_drag.alpha == pytest.approx(m.alpha_for(r_drag.apex_height))


def test_the_control_config_assumes_the_sim_balls_drag():
    assert ControlConfig().ball_drag == pytest.approx(KD, abs=5e-4)
