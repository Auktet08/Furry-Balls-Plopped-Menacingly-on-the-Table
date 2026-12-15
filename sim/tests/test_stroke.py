import math

import pytest

from sim.stroke import Stroke, design, fall_time, vertical_flight


def test_design_matches_the_bounce_conditions():
    d = design(0.25, 0.85, -4.9, cd=0.0)
    v = math.sqrt(2 * 9.81 * 0.25)
    assert d.period == pytest.approx(0.451, abs=0.001)
    assert d.u == pytest.approx((1 - 0.85) / (1 + 0.85) * v, rel=0.01)
    # paddle speed and acceleration at the impact phase, from the stroke itself (no lag, no ramp)
    s = Stroke(d, ramp=0.0)
    t = d.theta / d.omega + 10 * d.period
    h = 1e-5
    vel = (s.z(t + h) - s.z(t - h)) / (2 * h)
    acc = (s.z(t + h) - 2 * s.z(t) + s.z(t - h)) / h ** 2
    assert vel == pytest.approx(d.u, rel=0.01)
    assert acc == pytest.approx(-4.9, abs=0.05)
    assert d.amp == pytest.approx(0.0285, abs=0.001)          # about 3 cm
    assert d.peak_speed == pytest.approx(0.40, abs=0.01)
    assert d.peak_acc == pytest.approx(5.5, abs=0.1)


def test_drag_design_needs_a_faster_launch_and_returns_slower():
    d = design(0.25, 0.85, -4.9, cd=0.47)
    assert d.v_out > math.sqrt(2 * 9.81 * 0.25) > d.v_in
    apex, v_back, T = vertical_flight(d.v_out, 9.81, 0.5 * 1.2 * 0.47 * math.pi * 0.02 ** 2 / 0.0027)
    assert apex == pytest.approx(0.25, abs=1e-4)
    assert T == pytest.approx(d.period, abs=1e-6)


def test_phase_shift_blends_smoothly():
    d = design(0.25, 0.85, -4.9)
    s = Stroke(d, ramp=0.0)
    s.set_shift(0.5, 1.0, 1.2)
    assert s.shift_at(0.9) == 0.0
    assert s.shift_at(1.1) == pytest.approx(0.25)
    assert s.shift_at(1.3) == 0.5


def test_fall_time_without_drag():
    assert fall_time(0.3, 9.81, 0.0) == pytest.approx(math.sqrt(2 * 0.3 / 9.81), abs=1e-5)


@pytest.mark.parametrize("e", [0.75, 0.85, 0.92])
def test_lowpeak_stroke_keeps_the_impact_state_with_a_low_peak(e):
    from sim.stroke import design_lowpeak
    d = design(0.25, e, -4.9, cd=0.47)
    lp = design_lowpeak(d)
    assert lp.peak_speed <= 1.3 * lp.u
    _, z1, z2 = lp.profile(lp.theta)
    assert z1 * lp.omega == pytest.approx(d.u, rel=0.01)
    assert z2 * lp.omega ** 2 == pytest.approx(-4.9, rel=0.01)
    assert lp.period == d.period
