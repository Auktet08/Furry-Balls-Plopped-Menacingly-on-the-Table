"""bouncer r8-real's prediction step: the fixed-g fit, or with --pred-drag the fit with drag, on a flight with drag.
(The command itself needs recorded takes, which tests don't have.)"""

import pytest

from bouncer.bounce.control.ballistics import launch_speed
from bouncer.bounce.tools.r8_real import predict
from tests.test_ballistics import CONTACT, KD, camera, crossing, integrate

G = 9.81


def test_with_pred_drag_the_prediction_lands_on_the_contact():
    T, P = integrate([0.0, 0.4, CONTACT], [0.03, 0.0, launch_speed(0.25, G, KD)], 0.5)
    t_true, _ = crossing(T, P, CONTACT)
    Tc, Pc = camera(T, P, 0.084, t_true - 0.084)
    t_plain, _ = predict(Tc, Pc, CONTACT, t_true - 0.084)
    t_drag, _ = predict(Tc, Pc, CONTACT, t_true - 0.084, kd=KD)
    assert t_drag == pytest.approx(t_true, abs=1e-4)
    assert t_plain - t_true < -0.0008
