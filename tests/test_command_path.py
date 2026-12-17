import math

import numpy as np
import pytest

from bouncer.bounce.config import ArmResponseConfig
from bouncer.bounce.sim.command_path import CommandPath, fit_from_log

DT = 0.004                 # control period: 250 Hz


def run(cp, targets):
    out = [cp.step(u)[0].copy() for u in targets]
    return np.array(out)


def test_step_waits_out_the_dead_time_then_rises_without_overshoot():
    # 32 ms dead time (a whole number of 4 ms ticks, so the interpolated delay doesn't smear the step), tau 16 ms;
    # acceleration clamp out of the way (this is about the filter)
    cfg = ArmResponseConfig(lag=0.064, dead_share=0.5, jitter=0.0, qdd_max=1e6)
    cp = CommandPath(cfg, DT, np.zeros(6))
    n = 200
    u = np.zeros((n, 6))
    u[1:, 0] = 0.1                                                      # step at t = dt (tick 1)
    y = run(cp, u)[:, 0]
    t = np.arange(n) * DT - DT                                  # time since the step
    assert np.all(y[t < 0.032 - 1e-9] == 0)
    assert y[t > 0.036].min() > 0
    assert np.all(np.diff(y) >= -1e-15)                                 # monotone
    assert y.max() <= 0.1 + 1e-12                                       # no overshoot
    assert y[-1] == pytest.approx(0.1, abs=1e-4)


@pytest.mark.parametrize("lag,share", [(0.040, 0.5), (0.100, 0.3), (0.020, 0.8)])
def test_sinusoid_gain_and_phase_match_frequency_response(lag, share):
    cfg = ArmResponseConfig(lag=lag, dead_share=share, jitter=0.0)
    cp = CommandPath(cfg, DT, np.zeros(6))
    f, amp = 2.2, 0.05
    t = np.arange(int(6 / DT)) * DT
    u = np.zeros((len(t), 6))
    u[:, 1] = amp * np.sin(2 * math.pi * f * t)
    y = run(cp, u)[:, 1]
    k = t > 3.0                                                          # steady state
    A = np.stack([np.sin(2 * math.pi * f * t[k]), np.cos(2 * math.pi * f * t[k])], 1)
    s, c = np.linalg.lstsq(A, y[k], rcond=None)[0]
    gain, phase = math.hypot(s, c) / amp, math.atan2(c, s)
    g_ref, ph_ref = cp.frequency_response(f)
    assert gain == pytest.approx(g_ref, rel=0.01)
    assert math.degrees(abs(math.remainder(phase - ph_ref, 2 * math.pi))) < 1.0


def test_jump_beyond_the_speed_limit_is_rate_limited_and_counted():
    cfg = ArmResponseConfig(lag=0.010, dead_share=1.0, jitter=0.0, qd_max=math.pi, qdd_max=1e6)
    cp = CommandPath(cfg, DT, np.zeros(6))
    u = np.zeros((100, 6))
    u[1:, 2] = 0.5                                                      # 0.5 rad in one tick
    y = run(cp, u)[:, 2]
    assert np.max(np.abs(np.diff(y))) <= math.pi * DT + 1e-12
    assert cp.clamps > 0
    assert y[-1] == pytest.approx(0.5)


def test_jitter_moves_the_dead_time():
    free = dict(qd_max=[1e6] * 6, qdd_max=1e6)                         # clamps out of the way: this is the delay
    cfg = ArmResponseConfig(lag=0.040, dead_share=1.0, jitter=0.002, **free)
    cp = CommandPath(cfg, DT, np.zeros(6), rng=np.random.default_rng(0))
    t = np.arange(1000) * DT
    u = np.zeros((len(t), 6))
    u[:, 0] = np.sin(2 * math.pi * 2.2 * t)
    y = run(cp, u)[:, 0]
    cp0 = CommandPath(ArmResponseConfig(lag=0.040, dead_share=1.0, jitter=0.0, **free), DT, np.zeros(6))
    y0 = run(cp0, u)[:, 0]
    d = np.abs(y - y0)[100:]
    assert 0 < d.max() < 2 * math.pi * 2.2 * 0.0021


def synthetic_log(lag, share, seconds=10.0, seed=0):
    rng = np.random.default_rng(seed)
    cfg = ArmResponseConfig(lag=lag, dead_share=share, jitter=0.0)
    t = np.arange(int(seconds / DT)) * DT
    u = np.zeros((len(t), 6))
    for j in range(6):
        for f in rng.uniform(0.3, 4.0, 4):
            u[:, j] += 0.02 * np.sin(2 * math.pi * f * t + rng.uniform(0, 2 * math.pi))
    cp = CommandPath(cfg, DT, u[0])
    return t, u, run(cp, u)


@pytest.mark.parametrize("share", [0.3, 0.6])
def test_fit_recovers_the_total_lag(share):
    t, u, y = synthetic_log(0.050, share)
    fit = fit_from_log(t, u, y)
    assert fit["lag"] == pytest.approx(0.050, abs=0.002)
    assert fit["residual_rad"] < 1e-4


def test_fit_with_noise():
    t, u, y = synthetic_log(0.050, 0.5, seed=3)
    y = y + np.random.default_rng(4).normal(0, 1e-4, y.shape)
    fit = fit_from_log(t, u, y)
    assert fit["lag"] == pytest.approx(0.050, abs=0.005)
    assert fit["residual_rad"] == pytest.approx(1e-4, rel=0.2)
