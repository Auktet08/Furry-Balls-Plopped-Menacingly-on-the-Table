"""Ball flight maths: the fixed-g arc fit the predictor runs on, and the steady bounce the mirror law aims for.

An Arc is a ball flight under gravity alone:

    p(t) = p0 + v0 (t - t0) + 1/2 a (t - t0)^2,   a = (0, 0, -g)

fit_arc fits one to camera points by least squares with g held fixed: x and y are straight lines, z is a parabola
with known curvature, so the fit has only 6 unknowns and 4 points already pin it down. It ignores drag (up to ~6 % of
g at bounce speeds); the steady-bounce design below includes it.

A DragArc is the same flight with quadratic drag, a = -g z_hat - kd |v| v, in closed form (the section "Flight with
drag" below), and fit_drag_arc fits one. The predictor uses it when ControlConfig.ball_drag is set: with the camera
blind near each contact and ~55 ms late, the fixed-g model's drag error is what lets the apex wander
(docs/control-and-simulation.md, "Simulation levels").
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Arc:
    kd = 0.0                          # no drag (a class constant, not a field: DragArc's counterpart)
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


# ---- flight with drag -----------------------------------------------------------------------------------------------
#
# Quadratic drag, a = -g z_hat - kd |v| v, with |v| taken as the vertical speed alone. The ball's sideways speed is
# under ~0.1 m/s against up to ~2.5 m/s vertically, so the height has a closed form about the apex (t_a, z_a), with
# w = sqrt(g kd) and the terminal speed vt = sqrt(g / kd) (~8.6 m/s for the 40 mm, 2.7 g ball, kd ~0.131 /m):
#
#     s = t - t_a     falling (s >= 0):  z = z_a - ln(cosh(w s)) / kd     vz = -vt tanh(w s)
#                     rising  (s <  0):  z = z_a + ln(cos(w s)) / kd      vz = -vt tan(w s)
#
# kd -> 0 gives the parabola. The sideways motion stays a straight line: drag takes ~6 % off a sideways speed over a
# 25 cm bounce, a millimetre or two at the contact.

RISE_LIMIT = 1.55                     # w s is kept above -RISE_LIMIT (cos > 0): over 1.3 s before an apex, never a
                                      # ball's flight here, but a fit's first guess may ask


def drop_below_apex(s, g, kd):
    """(height below the apex, vertical speed) s after the apex (s < 0: before it), drag kd > 0 (1/m)."""
    w, vt = math.sqrt(g * kd), math.sqrt(g / kd)
    x = w * s
    if x >= 0:
        return math.log(math.cosh(x)) / kd, -vt * math.tanh(x)
    x = max(x, -RISE_LIMIT)
    return -math.log(math.cos(x)) / kd, -vt * math.tan(x)


def _drops_below_apex(s, g, kd):
    """drop_below_apex for an array of s."""
    w, vt = math.sqrt(g * kd), math.sqrt(g / kd)
    x = w * np.asarray(s, float)
    d, vz = np.empty_like(x), np.empty_like(x)
    fall = x >= 0
    d[fall], vz[fall] = np.log(np.cosh(x[fall])) / kd, -vt * np.tanh(x[fall])
    xr = np.maximum(x[~fall], -RISE_LIMIT)
    d[~fall], vz[~fall] = -np.log(np.cos(xr)) / kd, -vt * np.tan(xr)
    return d, vz


def apex_from_state(vz, g, kd):
    """Where the apex is for a ball whose vertical speed is vz now: (s, d), s the time since the apex (negative
    before it) and d the height below it."""
    vt = math.sqrt(g / kd)
    x = -math.atan(vz / vt) if vz > 0 else math.atanh(min(-vz / vt, 1.0 - 1e-12))
    s = x / math.sqrt(g * kd)
    return s, drop_below_apex(s, g, kd)[0]


def time_from_apex(h, g, kd):
    """Time to fall h (m, >= 0) from the apex: the descending crossing h below it, s after the apex."""
    return math.acosh(math.exp(kd * h)) / math.sqrt(g * kd)


def time_to_apex(h, g, kd):
    """Time to rise the last h (m, >= 0) to the apex: the ascending crossing h below it, s before the apex."""
    return math.acos(math.exp(-kd * h)) / math.sqrt(g * kd)


def launch_apex(v, g, kd):
    """Apex height of a ball launched straight up at v (m/s), with drag kd (0: the parabola's v^2 / 2g)."""
    if kd <= 0:
        return v * v / (2 * g)
    return math.log1p(v * v * kd / g) / (2 * kd)


def launch_speed(h, g, kd):
    """The launch speed that reaches an apex h above the launch, with drag kd (0: sqrt(2 g h))."""
    if kd <= 0:
        return math.sqrt(2 * g * h)
    return math.sqrt(g / kd * math.expm1(2 * kd * h))


def fall_speed(h, g, kd):
    """Speed after falling h from rest (the apex), with drag kd (0: sqrt(2 g h))."""
    if kd <= 0:
        return math.sqrt(2 * g * h)
    return math.sqrt(g / kd * -math.expm1(-2 * kd * h))


@dataclass(frozen=True)
class DragArc:
    """A ball flight under gravity and drag kd (the closed form above): its apex (t_a, z_a), and the sideways line
    through xy0 at t0 with velocity vxy. It offers what Arc offers, so the predictor and the mirror take either."""
    t0: float                         # reference time of the sideways line, s
    xy0: np.ndarray                   # x, y at t0, base frame, m
    vxy: np.ndarray                   # sideways velocity, m/s
    t_a: float                        # apex time, s
    z_a: float                        # apex height, base frame z, m
    g: float
    kd: float                         # drag, 1/m (> 0)

    def z(self, t):
        return self.z_a - drop_below_apex(t - self.t_a, self.g, self.kd)[0]

    def vz(self, t):
        return drop_below_apex(t - self.t_a, self.g, self.kd)[1]

    def position(self, t):
        s = t - self.t0
        return np.array([self.xy0[0] + self.vxy[0] * s, self.xy0[1] + self.vxy[1] * s, self.z(t)])

    def velocity(self, t):
        return np.array([self.vxy[0], self.vxy[1], self.vz(t)])

    def apex_time(self):
        return self.t_a

    def apex_z(self):
        return self.z_a

    def descending_crossing(self, z_plane):
        """The later time the flight comes down through height z_plane, or None if its apex is below the plane."""
        h = self.z_a - z_plane
        return None if h < 0 else self.t_a + time_from_apex(h, self.g, self.kd)

    def ascending_crossing(self, z_plane):
        """The earlier time the flight passes height z_plane (on its way up), or None."""
        h = self.z_a - z_plane
        return None if h < 0 else self.t_a - time_to_apex(h, self.g, self.kd)


DRAG_FIT_ITERATIONS = 6               # Gauss-Newton steps at most; a flight settles in 2-3 (step under 0.1 us)


def fit_drag_arc(times, points, g, kd):
    """Least-squares DragArc through camera points (N >= 2), drag kd > 0. The sideways line is fit_arc's. The height
    has two unknowns, the apex time and height: the height enters linearly, so it is solved for at every
    Gauss-Newton step on the apex time, which starts from the fixed-g fit's apex. If the steps don't settle the
    fixed-g Arc is returned (not seen on a ball's flight)."""
    start = fit_arc(times, points, g)
    T = np.asarray(times, float)
    Z = np.asarray(points, float)[:, 2]
    t_a = start.apex_time()
    for _ in range(DRAG_FIT_ITERATIONS):
        d, vz = _drops_below_apex(T - t_a, g, kd)
        r = Z + d
        r -= r.mean()                 # residuals with the best apex height for this apex time
        J = vz - vz.mean()            # their derivative with respect to the apex time
        den = float(J @ J)
        if not np.isfinite(den) or den < 1e-12:
            return start
        step = -float(J @ r) / den
        t_a += step
        if abs(step) < 1e-7:
            break
    else:
        return start
    d, _ = _drops_below_apex(T - t_a, g, kd)
    return DragArc(start.t0, start.p0[:2].copy(), start.v0[:2].copy(), float(t_a), float(np.mean(Z + d)), g, kd)
