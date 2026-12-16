"""Ball flight maths: the fixed-g arc fit the predictor runs on, and the steady bounce the mirror law aims for.

An Arc is a ball flight under gravity alone:

    p(t) = p0 + v0 (t - t0) + 1/2 a (t - t0)^2,   a = (0, 0, -g)

fit_arc fits one to camera points by least squares with g held fixed: x and y are straight lines, z is a parabola
with known curvature, so the fit has only 6 unknowns and 4 points already pin it down. Drag is ignored by the fit
(about 2 % of g at bounce speeds); the steady-bounce design below includes it.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Arc:
    t0: float                         # reference time, s
    p0: np.ndarray                    # position at t0, base frame, m
    v0: np.ndarray                    # velocity at t0, m/s
    g: float

    def position(self, t):
        s = t - self.t0
        return np.array([self.p0[0] + self.v0[0] * s,
                         self.p0[1] + self.v0[1] * s,
                         self.p0[2] + self.v0[2] * s - 0.5 * self.g * s * s])

    def velocity(self, t):
        return np.array([self.v0[0], self.v0[1], self.v0[2] - self.g * (t - self.t0)])

    def z(self, t):
        s = t - self.t0
        return self.p0[2] + self.v0[2] * s - 0.5 * self.g * s * s

    def vz(self, t):
        return self.v0[2] - self.g * (t - self.t0)

    def apex_time(self):
        return self.t0 + self.v0[2] / self.g

    def apex_z(self):
        return self.p0[2] + self.v0[2] ** 2 / (2 * self.g)

    def descending_crossing(self, z_plane):
        """The later time the arc comes down through height z_plane, or None if its apex is below the plane."""
        h = self.apex_z() - z_plane
        if h < 0:
            return None
        return self.apex_time() + math.sqrt(2 * h / self.g)

    def ascending_crossing(self, z_plane):
        """The earlier time the arc passes height z_plane (on its way up), or None."""
        h = self.apex_z() - z_plane
        if h < 0:
            return None
        return self.apex_time() - math.sqrt(2 * h / self.g)


def fit_arc(times, points, g):
    """Least-squares fixed-g arc through camera points. times: (N,), points: (N, 3), N >= 2. The reference time is
    the last point's, where the fit is best pinned down."""
    T = np.asarray(times, float)
    P = np.asarray(points, float)
    t0 = T[-1]
    s = T - t0
    A = np.stack([np.ones_like(s), s], 1)
    rhs = P.copy()
    rhs[:, 2] += 0.5 * g * s * s                      # move the known gravity term to the measured side
    coef = np.linalg.lstsq(A, rhs, rcond=None)[0]     # (2, 3): row 0 position at t0, row 1 velocity
    return Arc(float(t0), coef[0].copy(), coef[1].copy(), g)


def fit_rms(arc, times, points):
    """RMS distance of the points from the arc, m."""
    P = np.asarray(points, float)
    pred = np.array([arc.position(t) for t in times])
    return float(np.sqrt(np.mean(np.sum((P - pred) ** 2, axis=1))))


# ---- the steady bounce (with drag) ----------------------------------------------------------------------------------

def drag_per_mass(cd, rho, r_ball, m_ball):
    """kd in a = -kd |v| v."""
    return 0.5 * rho * cd * math.pi * r_ball ** 2 / m_ball


def vertical_flight(v0, g, kd):
    """Ball launched straight up at v0 with drag kd. -> (apex height, speed when back at launch height, flight time).
    RK4 at 0.1 ms."""
    dt = 1e-4
    z, v, t, apex = 0.0, v0, 0.0, 0.0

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
    while True:
        v_new = v + (-g - kd * abs(v) * v) * dt
        z_new = z + 0.5 * (v + v_new) * dt
        if z_new <= -h:
            return t + dt * (z + h) / (z - z_new)
        z, v, t = z_new, v_new, t + dt


@dataclass(frozen=True)
class SteadyBounce:
    """The bounce that repeats itself at the target apex."""
    apex: float                       # target apex above the contact height, m
    e: float                          # restitution assumed
    v_out: float                      # launch speed that reaches the apex (with drag), m/s
    v_in: float                       # speed the ball comes back at, m/s
    paddle_speed: float               # upward paddle speed at impact that relaunches v_in to v_out, m/s
    flight_time: float                # s

    @property
    def alpha(self):
        """The mirror law's alpha for this bounce: paddle speed over ball speed at impact."""
        return self.paddle_speed / self.v_in


def steady_bounce(apex, e, g=9.81, cd=0.47, rho=1.2, r_ball=0.020, m_ball=0.0027):
    """Impact law: v_out = e v_in + (1 + e) u, so u = (v_out - e v_in) / (1 + e). Without drag alpha = (1-e)/(1+e)."""
    kd = drag_per_mass(cd, rho, r_ball, m_ball)
    if kd > 0:
        lo, hi = math.sqrt(2 * g * apex), 2 * math.sqrt(2 * g * apex)
        for _ in range(60):                           # bisect the launch speed that reaches the apex with drag
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if vertical_flight(mid, g, kd)[0] < apex else (lo, mid)
        v_out = 0.5 * (lo + hi)
        _, v_in, flight_time = vertical_flight(v_out, g, kd)
    else:
        v_out = v_in = math.sqrt(2 * g * apex)
        flight_time = 2 * v_out / g
    return SteadyBounce(apex, e, v_out, v_in, (v_out - e * v_in) / (1 + e), flight_time)
