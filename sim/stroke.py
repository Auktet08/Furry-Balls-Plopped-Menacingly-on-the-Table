"""The paddle's vertical stroke, designed from the target apex, restitution and paddle acceleration at impact.

Steady bouncing needs, at every impact (ball speeds measured upward from the impact point):
  - the ball to leave at the speed that reaches the target apex (v_out), and arrive back at v_in (= v_out without
    drag; a little less with drag, found by integrating the vertical flight);
  - the paddle to move up at u = (v_out - e v_in) / (1 + e)   [no drag: u = v (1 - e) / (1 + e)];
  - one stroke period per flight: T = flight time.

The paddle height follows z(t) = A sin(phase), phase = w t + phase0. At the impact phase theta it moves up at u and
accelerates at a_impact (negative: slowing down). A slowing paddle is what makes the passive bounce stable: errors
in impact timing shrink by about e per bounce for -2g(1+e^2)/(1+e)^2 < a_impact < 0 (Holmes 1982; Ronsse & Sternad
2010); the default a_impact = -g/2 sits mid-window. Solving A w cos(theta) = u and -A w^2 sin(theta) = a_impact
gives A and theta.

The commanded amplitude is A divided by the command path's gain at the stroke frequency; the phase lag is not
compensated, because the ball locks to the paddle's actual motion, not to the command.

Shapes:
  sine      the sinusoid above
  lowpeak   the same impact state (speed u and acceleration a_impact at impact, same period) with the peak paddle
            speed only peak_ratio (1.25) times u instead of ~1.9 u: the paddle velocity is a flattened sinusoid,
            V tanh(k sin(phase)) / tanh(k), with V = peak_ratio u and k, theta solved for the impact state. For a
            lab TCP speed limit. Its harmonics would be distorted by the command path's filter, so the command
            pre-compensates the filter exactly (z + 2 tau z' + tau^2 z''), leaving only the dead time as lag.
  still     no stroke (the paddle holds the working pose): drop tests and checks
"""

import math
from dataclasses import dataclass

import numpy as np

from sim.impact import drag_coeff


def vertical_flight(v0, g, kd):
    """Ball launched straight up at v0 with drag k/m = kd (F/m = -kd |v| v). -> (apex height, speed when it is back
    at launch height, flight time). Integrated with RK4 at 0.1 ms."""
    dt = 1e-4
    z, v, t = 0.0, v0, 0.0
    apex = 0.0

    def acc(v):
        return -g - kd * abs(v) * v

    while True:
        k1v, k1z = acc(v), v
        k2v, k2z = acc(v + 0.5 * dt * k1v), v + 0.5 * dt * k1v
        k3v, k3z = acc(v + 0.5 * dt * k2v), v + 0.5 * dt * k2v
        k4v, k4z = acc(v + dt * k3v), v + dt * k3v
        z_new = z + dt / 6 * (k1z + 2 * k2z + 2 * k3z + k4z)
        v_new = v + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        apex = max(apex, z_new)
        if z_new < 0 and t > 0:
            f = z / (z - z_new)                       # linear interpolation to the crossing
            return apex, -(v + f * (v_new - v)), t + f * dt
        z, v, t = z_new, v_new, t + dt


def fall_time(h, g, kd):
    """Time to fall h from rest with drag."""
    dt = 1e-4
    z, v, t = 0.0, 0.0, 0.0
    while z > -h:
        a = -g - kd * abs(v) * v
        v_new = v + a * dt
        z_new = z + 0.5 * (v + v_new) * dt
        if z_new <= -h:
            return t + dt * (z + h) / (z - z_new)
        z, v, t = z_new, v_new, t + dt
    return t


@dataclass
class StrokeDesign:
    apex: float
    e: float
    a_impact: float
    v_out: float
    v_in: float
    u: float                # paddle speed at impact (up)
    period: float
    omega: float
    amp: float              # actual paddle amplitude, m
    theta: float            # impact phase, rad
    peak_speed: float
    peak_acc: float
    shape: str = "sine"
    table: tuple = None     # lowpeak: (phase grid, z, dz/dphase, d2z/dphase2) over one period

    @property
    def freq(self):
        return 1.0 / self.period

    @property
    def z_impact(self):
        """Paddle height at impact, relative to the stroke's mid height."""
        if self.table is not None:
            return self.profile(self.theta)[0]
        return self.amp * math.sin(self.theta)

    def profile(self, ph):
        """Lowpeak: (z, dz/dphase, d2z/dphase2) at phase ph, interpolated from the table."""
        grid, z, z1, z2 = self.table
        x = ph % (2 * math.pi)
        return tuple(float(np.interp(x, grid, a, period=2 * math.pi)) for a in (z, z1, z2))


def design(apex, e, a_impact, g=9.81, cd=0.0, rho=1.2, r_ball=0.02, m_ball=0.0027):
    kd = drag_coeff(cd, rho, r_ball) / m_ball
    if kd > 0:
        lo, hi = math.sqrt(2 * g * apex), 2 * math.sqrt(2 * g * apex)
        for _ in range(60):                           # launch speed that reaches the apex with drag
            mid = 0.5 * (lo + hi)
            if vertical_flight(mid, g, kd)[0] < apex:
                lo = mid
            else:
                hi = mid
        v_out = 0.5 * (lo + hi)
        _, v_in, T = vertical_flight(v_out, g, kd)
    else:
        v_out = v_in = math.sqrt(2 * g * apex)
        T = 2 * v_out / g
    u = (v_out - e * v_in) / (1 + e)
    w = 2 * math.pi / T
    A = math.hypot(u / w, a_impact / w ** 2)
    theta = math.atan2(-a_impact / w ** 2, u / w)
    return StrokeDesign(apex, e, a_impact, v_out, v_in, u, T, w, A, theta, A * w, A * w * w)


def design_lowpeak(des, peak_ratio=1.25, n=4096):
    """Lowpeak stroke with the same period and impact state (u, a_impact) as the sine design des."""
    u, a, w = des.u, des.a_impact, des.omega
    V = peak_ratio * u
    s_i = u / V

    def at(k):                       # impact phase and acceleration there for flattening k
        sin_ph = math.atanh(s_i * math.tanh(k)) / k
        ph = math.pi - math.asin(sin_ph)                   # on the falling side of the velocity: slowing down
        ds = k * math.cos(ph) * (1 - (s_i * math.tanh(k)) ** 2) / math.tanh(k)
        return ph, w * V * ds

    lo, hi = 1e-3, 40.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if at(mid)[1] > a:           # not steep enough yet: flatten more
            lo = mid
        else:
            hi = mid
    k = 0.5 * (lo + hi)
    theta, _ = at(k)
    grid = np.linspace(0, 2 * math.pi, n, endpoint=False)
    v = V * np.tanh(k * np.sin(grid)) / math.tanh(k)                  # paddle speed, m/s
    z1 = v / w                                                         # dz/dphase
    z = np.cumsum(z1) * (grid[1] - grid[0])
    z -= z.mean()
    z2 = np.gradient(z1, grid[1] - grid[0])                            # d2z/dphase2 (smooth for any k used)
    acc = z2 * w * w
    return StrokeDesign(des.apex, des.e, a, des.v_out, des.v_in, u, des.period, w, float((z.max() - z.min()) / 2),
                        float(theta), float(np.abs(v).max()), float(np.abs(acc).max()), "lowpeak", (grid, z, z1, z2))


class Stroke:
    """Commanded paddle height offset (from the working point) over time, with an amplitude ramp at the start and a
    phase offset the controller can move (timing trims). Actual phase = commanded phase + lag phase."""

    def __init__(self, des, shape="sine", gain=1.0, lag_phase=0.0, ramp=0.5, phase0=0.0, tau_comp=0.0):
        self.des, self.shape, self.ramp = des, shape, ramp
        self.amp_cmd = des.amp / gain if shape != "still" else 0.0
        if shape == "lowpeak":                 # command = filter inverse of the profile (lag then = dead time)
            grid, z, z1, z2 = des.table
            w = des.omega
            self.table_cmd = (grid, z + 2 * tau_comp * w * z1 + (tau_comp * w) ** 2 * z2)
        self.lag_phase = lag_phase
        self.phase0 = phase0
        self.shift = 0.0                     # current phase shift (controller), rad
        self._ramp_from = self._ramp_to = 0.0
        self._ramp_t0 = self._ramp_t1 = -1.0

    @property
    def z_impact(self):
        """Paddle height offset at the designed impact."""
        return self.des.z_impact

    @property
    def v_out(self):
        """Launch speed that reaches the target apex."""
        return self.des.v_out

    def set_shift(self, new_shift, t0, t1):
        """Move the phase shift to new_shift, smoothly (cosine blend) between t0 and t1."""
        self._ramp_from, self._ramp_to = self.shift_at(t0), new_shift
        self._ramp_t0, self._ramp_t1 = t0, max(t1, t0 + 1e-6)

    def shift_at(self, t):
        if t >= self._ramp_t1:
            return self._ramp_to
        if t <= self._ramp_t0:
            return self._ramp_from
        s = (t - self._ramp_t0) / (self._ramp_t1 - self._ramp_t0)
        return self._ramp_from + (self._ramp_to - self._ramp_from) * 0.5 * (1 - math.cos(math.pi * s))

    def cmd_phase(self, t):
        return self.des.omega * t + self.phase0 + self.shift_at(t)

    def z(self, t):
        if self.shape == "still":
            return 0.0
        env = 1.0 if t >= self.ramp else 0.5 * (1 - math.cos(math.pi * t / self.ramp))
        if self.shape == "lowpeak":
            grid, zc = self.table_cmd
            return env * float(np.interp(self.cmd_phase(t) % (2 * math.pi), grid, zc, period=2 * math.pi))
        return env * self.amp_cmd * math.sin(self.cmd_phase(t))
