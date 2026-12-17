"""BallPredictor on synthetic camera points: release detection, fitting, rebounds and breaks."""

import numpy as np
import pytest

from bouncer.bounce.config import PredictorConfig
from bouncer.bounce.control.predictor import BallPredictor

G = 9.81
CONTACT = 0.27                     # ball-centre height at contact (face 0.25 + radius 0.02)
RATE = 120.0


def flight(t0, p0, v0, t_from, t_to, noise=0.0, seed=0):
    """Points of a free flight p(t) = p0 + v0 (t - t0) - g/2 (t - t0)^2 at camera rate over [t_from, t_to)."""
    rng = np.random.default_rng(seed)
    out = []
    for t in np.arange(t_from, t_to, 1 / RATE):
        s = t - t0
        p = np.array([p0[0] + v0[0] * s, p0[1] + v0[1] * s, p0[2] + v0[2] * s - 0.5 * G * s * s])
        out.append((float(t), p + rng.normal(0, noise, 3)))
    return out


def held(t_from, t_to, p, noise=0.0005, seed=1):
    rng = np.random.default_rng(seed)
    return [(float(t), np.asarray(p, float) + rng.normal(0, noise, 3)) for t in np.arange(t_from, t_to, 1 / RATE)]


def feed(pred, points):
    return [pred.ingest_point(t, p) for t, p in points]


@pytest.fixture
def pred():
    return BallPredictor(PredictorConfig(), CONTACT, G)


def test_held_ball_is_not_a_flight(pred):
    results = feed(pred, held(0.0, 1.0, [0, 0.4, 0.52]))
    assert not any(refit for refit, _ in results)
    assert pred.predict_flight() is None and not pred.in_flight


def test_release_starts_flight_zero_with_a_good_impact_prediction(pred):
    feed(pred, held(0.0, 1.0, [0.01, 0.4, 0.52]))
    pts = flight(1.0, [0.01, 0.4, 0.52], [0, 0, 0], 1.0, 1.15, noise=0.001)
    feed(pred, pts)
    f = pred.predict_flight()
    assert pred.in_flight and f.bounce_idx == 0 and pred.bounce_idx == 0
    t_true = 1.0 + np.sqrt(2 * (0.52 - CONTACT) / G)
    assert f.t_impact == pytest.approx(t_true, abs=0.005)
    assert f.apex_height == pytest.approx(0.52 - CONTACT, abs=0.01)
    assert f.v_impact[2] < 0


def test_slowly_lowered_ball_is_not_a_release(pred):
    # the hand lowers the ball 3 cm at 0.1 m/s: below its top, but no free fall
    pts = [(t, np.array([0, 0.4, 0.55 - 0.1 * max(0.0, t - 0.5)])) for t in np.arange(0, 0.8, 1 / RATE)]
    feed(pred, pts)
    assert not pred.in_flight


def test_rebound_starts_the_next_flight_once_and_the_old_arc_bridges_the_gap(pred):
    feed(pred, flight(0.0, [0, 0.4, 0.52], [0, 0, 0], 0.0, 0.18))      # falls toward contact at ~0.226 s
    f0 = pred.predict_flight()
    t_hit = f0.t_impact
    # hidden around the contact; the rebound is seen from 84 ms after it
    rebound = flight(t_hit, [0, 0.4, CONTACT], [0, 0, 2.2], t_hit + 0.084, t_hit + 0.30)
    results = feed(pred, rebound[:3])
    assert [nb for _, nb in results] == [True, False, False]         # one new bounce, not one per point
    assert pred.bounce_idx == 1
    assert pred.predict_flight().bounce_idx == 0                       # still the old arc (3 points < 4)
    feed(pred, rebound[3:])
    f1 = pred.predict_flight()
    assert f1.bounce_idx == 1
    assert f1.apex_height == pytest.approx(2.2 ** 2 / (2 * G), abs=0.005)


def test_ball_caught_mid_fall_sends_the_predictor_back_to_waiting(pred):
    feed(pred, flight(0.0, [0, 0.4, 0.52], [0, 0, 0], 0.0, 0.12))
    assert pred.in_flight
    pred.ingest_point(0.13, np.array([0.0, 0.4, 0.50]))               # 10 cm above where the arc puts it
    assert not pred.in_flight and pred.predict_flight() is None


def test_lookahead_is_height_above_contact(pred):
    feed(pred, flight(0.0, [0, 0.4, 0.52], [0, 0, 0], 0.0, 0.12))
    b, vb = pred.eval_lookahead(0.12, 0.04)
    s = 0.16
    assert b == pytest.approx(0.52 - 0.5 * G * s * s - CONTACT, abs=1e-6)
    assert vb == pytest.approx(-G * s, abs=1e-6)


def test_reset_forgets_everything(pred):
    feed(pred, flight(0.0, [0, 0.4, 0.52], [0, 0, 0], 0.0, 0.12))
    pred.reset()
    assert pred.predict_flight() is None and pred.eval_lookahead(0.2, 0.04) is None and pred.bounce_idx == 0
