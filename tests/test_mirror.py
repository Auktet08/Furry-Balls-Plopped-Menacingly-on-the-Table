"""MirrorLaw against a stub predictor whose flight is a known parabola."""

import numpy as np
import pytest

from bouncer.bounce.config import MirrorConfig
from bouncer.bounce.control.ballistics import Arc
from bouncer.bounce.control.mirror import MirrorLaw
from bouncer.bounce.control.predictor import FlightPrediction

G = 9.81
Z_NOM = 0.25


class StubPredictor:
    """A falling ball: b(t) = h0 - g/2 (t - t0)^2 above contact, contact at t0 + sqrt(2 h0 / g)."""

    contact_height = 0.27

    def __init__(self, h0=0.25, t0=0.0, bounce_idx=1):
        self.h0, self.t0, self.bounce_idx = h0, t0, bounce_idx
        self.t_impact = t0 + np.sqrt(2 * h0 / G)
        self.arc = Arc(t0, np.array([0.0, 0.4, self.contact_height + h0]), np.zeros(3), G)

    def eval_lookahead(self, t_now, tau):
        s = t_now + tau - self.t0
        return self.h0 - 0.5 * G * s * s, -G * s

    def predict_flight(self):
        return FlightPrediction(self.bounce_idx, self.t0, self.h0, self.t_impact, np.zeros(3), np.zeros(3))


DESIGN_NOTES = dict(bridge="old_arc", turn="hold", blend_on="refit", alpha_from="apex")   # the notes' choices


def law(**kw):
    """A MirrorLaw with the design notes' choices unless kw overrides them."""
    return MirrorLaw(MirrorConfig(**{**DESIGN_NOTES, **kw}), Z_NOM)


def test_plain_mirror_without_a_recent_refit():
    m, pred = law(first_fall_ease=False), StubPredictor()
    z = m.step(0.05, 0.004, pred)
    b, _ = pred.eval_lookahead(0.05, m.tau_lag)
    assert z == pytest.approx(Z_NOM - m.alpha * b)


def test_energy_gain_raises_alpha_for_a_low_flight_and_clamps_it():
    m = law()
    m.update_energy_gain(0.20)
    assert m.alpha == pytest.approx(0.099 + 0.6 * 0.05)
    m.update_energy_gain(-1.0)
    assert m.alpha == 0.30
    m.update_energy_gain(2.0)
    assert m.alpha == 0.0


def test_refit_blend_never_steps_the_command():
    m, pred = law(first_fall_ease=False), StubPredictor()
    m.z_cmd = Z_NOM + 0.03                         # the command was somewhere else when the refit came in
    m.on_refit(0.05)
    z0 = m.step(0.05, 0.004, pred)
    assert z0 == pytest.approx(Z_NOM + 0.03)       # w = 0 at the refit itself
    z_late = m.step(0.05 + 0.06, 0.004, pred)
    b, _ = pred.eval_lookahead(0.11, m.tau_lag)
    assert z_late == pytest.approx(Z_NOM - m.alpha * b)   # fully on the new curve after T_b


def test_contact_hold_keeps_the_paddle_rising_for_half_the_lag():
    m, pred = law(first_fall_ease=False), StubPredictor()
    dt = 0.004
    t = pred.t_impact - 0.1
    zs = []
    while t < pred.t_impact + 0.06:
        zs.append((t, m.step(t, dt, pred)))
        t += dt
    hold = [(t, z) for t, z in zs if pred.t_impact <= t < m.contact_hold_until]
    assert m.hold_armed_bounce == pred.bounce_idx
    assert m.contact_hold_until == pytest.approx(pred.t_impact + 0.5 * m.tau_lag)
    assert len(hold) >= 3 and all(z2 > z1 for (_, z1), (_, z2) in zip(hold, hold[1:]))


def test_first_fall_eases_in_from_where_the_paddle_waits():
    for mode, z_wait in (("apex_pose", Z_NOM - 0.099 * 0.25), ("nominal", Z_NOM)):
        m, pred = law(first_fall_from=mode), StubPredictor(bounce_idx=0)
        assert m.z_start == pytest.approx(z_wait)
        z_first = m.step(0.0, 0.004, pred)
        assert z_first == pytest.approx(z_wait)    # no jump at the first fit from where the paddle waited
        t_contact_cmd = pred.t_impact - m.tau_lag
        z_at_contact = m.step(t_contact_cmd, 0.004, pred)
        b, _ = pred.eval_lookahead(t_contact_cmd, m.tau_lag)
        assert z_at_contact == pytest.approx(Z_NOM - m.alpha * b, abs=1e-9)   # the flight's own alpha by then


def command_speed_one_lag_before_contact(mode, h0):
    """(commanded paddle speed, the plain mirror's) one assumed lag before the command's contact, on a first fall
    from h0 first fitted 45 ms after the release."""
    m, pred = law(first_fall_from=mode, alpha_from="fit"), StubPredictor(h0=h0, bounce_idx=0)
    dt, t, ts, zs = 0.004, 0.045, [], []
    t_check = pred.t_impact - 2 * m.tau_lag
    while t <= t_check + 2 * dt:
        ts.append(t)
        zs.append(m.step(t, dt, pred))
        t += dt
    k = int(np.searchsorted(ts, t_check))
    _, vb = pred.eval_lookahead(ts[k], m.tau_lag)
    return (zs[k + 1] - zs[k - 1]) / (ts[k + 1] - ts[k - 1]), -m.alpha * vb


def test_a_low_first_fall_finds_the_paddle_already_rising_only_from_the_apex_pose():
    """Waiting at the nominal height, the mirror term must ease in from 0: on a 15 cm drop the dip comes so late that
    one arm lag before the contact the command is still going down, and the arm meets the ball with a still paddle
    (in the drop set: 15 dead balls in 200, all low drops). From the apex pose it is already rising."""
    v_nominal, v_mirror = command_speed_one_lag_before_contact("nominal", 0.15)
    assert v_mirror > 0.15 and v_nominal < 0.0
    for h0 in (0.15, 0.25):
        v_apex, v_mirror = command_speed_one_lag_before_contact("apex_pose", h0)
        assert v_apex > 0.75 * v_mirror


def test_no_flight_holds_the_last_command():
    class Empty:
        bounce_idx = 0
        arc = None

        def eval_lookahead(self, t, tau):
            return None

        def predict_flight(self):
            return None
    m = law()
    assert m.step(0.0, 0.004, Empty()) == m.z_start      # where the paddle waits for a drop


def test_rebound_bridge_follows_the_predicted_rebound_after_the_contact():
    """bridge "rebound": past the predicted contact (in look-ahead time) the paddle mirrors the rebound the impact law
    predicts (the ball going back up), not the old arc running on below the contact plane."""
    old = law(first_fall_ease=False, refit_blend_s=0.0)
    new = law(first_fall_ease=False, refit_blend_s=0.0, bridge="rebound")
    pred = StubPredictor()
    t = pred.t_impact - new.tau_lag + 0.06                     # look-ahead 60 ms past the contact
    z_old, z_new = old.step(t, 0.004, pred), new.step(t, 0.004, pred)
    assert z_old > Z_NOM + 0.01                                # old arc: b < 0, the paddle keeps climbing
    assert z_new < Z_NOM                                       # rebound: b > 0 again, the paddle sinks below z_nom
    e, a = new.cfg.e_assumed, new.alpha
    v_out = (e + (1 + e) * a) * np.sqrt(2 * G * pred.h0)
    s = 0.06
    b_rebound = v_out * s - 0.5 * G * s * s
    assert z_new == pytest.approx(Z_NOM - new.alpha_for(v_out ** 2 / (2 * G)) * b_rebound, abs=1e-9)


def test_cubic_turn_is_continuous_through_the_contact():
    m = law(first_fall_ease=False, bridge="rebound", turn="cubic", refit_blend_s=0.0)
    pred = StubPredictor()
    dt = 0.001
    ts = np.arange(pred.t_impact - 0.15, pred.t_impact + 0.25, dt)
    z = np.array([m.step(t, dt, pred) for t in ts])
    v = np.diff(z) / dt
    assert np.max(np.abs(np.diff(v))) / dt < 30.0              # no step in speed (bounded acceleration)
    i_contact = int(np.searchsorted(ts, pred.t_impact - m.tau_lag))
    assert v[i_contact + 5] > 0                                # still rising just past the command's contact


def test_blend_on_new_flight_ignores_refits():
    m = law(first_fall_ease=False, blend_on="new_flight")
    pred = StubPredictor()
    m.step(0.0, 0.004, pred)
    m.z_cmd = Z_NOM + 0.02
    m.on_refit(0.004)                                          # a refit of the same flight: no blend
    z = m.step(0.004, 0.004, pred)
    b, _ = pred.eval_lookahead(0.004, m.tau_lag)
    assert z == pytest.approx(Z_NOM - m.alpha * b)


def test_alpha_from_fit_uses_the_flights_own_apex():
    m = law(first_fall_ease=False, alpha_from="fit")
    pred = StubPredictor(h0=0.20)
    m.step(0.0, 0.004, pred)
    assert m.alpha == pytest.approx(0.099 + 0.6 * 0.05)


@pytest.mark.parametrize("field_name", ["bridge", "turn", "blend_on", "alpha_from"])
def test_an_unknown_option_name_is_refused(field_name):
    with pytest.raises(ValueError, match=field_name):
        MirrorLaw(MirrorConfig(**{field_name: "nonsense"}), 0.25)
