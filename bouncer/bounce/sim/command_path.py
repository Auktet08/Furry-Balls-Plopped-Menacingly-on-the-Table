"""The simulated arm's response: the joint targets the control loop streams become the arm's actual joint motion.
A model of what the Lite 6's servo mode does with set_servo_angle_j targets, to be fitted to a logged target/actual
stream from the real arm (fit_from_log; bouncer/bounce/tools/fit_lag.py runs it on a cycle log).

Per joint, in order:
  1. dead time Td (a ring buffer, read with linear interpolation; optional +/- jitter per tick)
  2. a critically damped second-order filter, both poles at -1/tau (no overshoot)
  3. joint speed (per joint) and acceleration clamps (counted when they act). The clamp is a plain rate limiter: a
     command far beyond the limits overshoots after it. The stroke stays well inside them (envelope report).

The sweep's lag axis is one number, the total effective lag L = Td + 2 tau (the filter's low-frequency group delay
is 2 tau), split by `dead_share`: Td = share * L, tau = (1 - share) * L / 2. Saturday's fit may land anywhere in that
split, so the sweep randomizes it.

The filter is discretized exactly for an input held over each tick; the held value is the mean of the delayed
target at the tick's start and end, which keeps the model's phase within a fraction of a degree of the continuous
response that `frequency_response` returns.
"""

import math

import numpy as np


def _phi(tau, dt):
    """Exact one-tick transition of the error state (x - u, v) for the critically damped filter."""
    w = 1.0 / tau
    e = math.exp(-w * dt)
    return e * np.array([[1 + w * dt, dt], [-w * w * dt, 1 - w * dt]])


def split_lag(lag, share):
    return share * lag, (1 - share) * lag / 2


class CommandPath:
    def __init__(self, cfg, dt, q0, rng=None):
        """cfg: ArmResponseConfig; dt: control period (one step() per tick), s; q0: joint angles at rest."""
        self.cfg = cfg
        self.dt = dt
        self.Td, self.tau = split_lag(cfg.lag, cfg.dead_share)
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self.Phi = _phi(self.tau, self.dt) if self.tau > 1e-9 else None
        q0 = np.asarray(q0, float)
        self.n_hist = int(math.ceil((self.Td + cfg.jitter) / self.dt)) + 3
        self.hist = np.tile(q0, (self.n_hist, 1))     # hist[k % n_hist] = target at tick k
        self.k = 0
        self.u_prev = q0.copy()                      # delayed target at the previous tick
        self.x, self.v = q0.copy(), np.zeros_like(q0)  # filter state
        self.q, self.qd = q0.copy(), np.zeros_like(q0)  # output after the clamps
        self.clamps = 0                              # ticks on which a clamp acted
        self.qd_max = np.asarray(cfg.qd_max, float)  # one number for all joints, or one per joint

    def _delayed(self):
        D = self.Td
        if self.cfg.jitter:
            D = max(0.0, D + self.rng.uniform(-self.cfg.jitter, self.cfg.jitter))
        s = self.k - D / self.dt
        m = math.floor(s)
        f = s - m
        m = max(m, self.k - self.n_hist + 2)          # unwritten slots still hold q0
        a, b = self.hist[m % self.n_hist], self.hist[(m + 1) % self.n_hist]
        return (1 - f) * a + f * b

    def step(self, q_target):
        """Advance one control tick with a new target. -> (actual q, actual qd) at this tick."""
        self.k += 1
        self.hist[self.k % self.n_hist] = q_target
        u_d = self._delayed()
        u = 0.5 * (u_d + self.u_prev)
        self.u_prev = u_d
        if self.Phi is None:
            self.x, self.v = u_d.copy(), (u_d - self.x) / self.dt
        else:
            e0, e1 = self.x - u, self.v
            P = self.Phi
            self.x = u + P[0, 0] * e0 + P[0, 1] * e1
            self.v = P[1, 0] * e0 + P[1, 1] * e1
        # clamps on the output
        dt, c = self.dt, self.cfg
        v_d = (self.x - self.q) / dt
        v = np.clip(v_d, self.qd - c.qdd_max * dt, self.qd + c.qdd_max * dt)
        v = np.clip(v, -self.qd_max, self.qd_max)
        if np.any(np.abs(v - v_d) > 1e-12):
            self.clamps += 1
            self.qd = v
        else:
            self.qd = self.v.copy()                   # unclamped: the filter's own (exact) speed
        self.q = self.q + v * dt
        return self.q, self.qd

    def frequency_response(self, f):
        """Gain and phase (rad, negative = lag) of the unclamped path at frequency f, Hz."""
        return frequency_response(f, self.Td, self.tau)


def frequency_response(f, Td, tau):
    w = 2 * math.pi * f
    return 1.0 / (1.0 + (w * tau) ** 2), -w * Td - 2 * math.atan(w * tau)


def _filter_many(u, taus, dt):
    """Run the filter (no dead time, no clamps) on u (N x J) for every tau at once -> (len(taus), N, J)."""
    N, J = u.shape
    taus = np.asarray(taus, float)
    out = np.empty((len(taus), N, J))
    P = np.array([_phi(t, dt) if t > 1e-9 else np.zeros((2, 2)) for t in taus])   # (T, 2, 2)
    zero = taus <= 1e-9
    x = np.tile(u[0], (len(taus), 1))
    v = np.zeros_like(x)
    out[:, 0] = x
    for k in range(1, N):
        uk = 0.5 * (u[k] + u[k - 1])
        e0, e1 = x - uk, v
        x = uk + P[:, 0, 0, None] * e0 + P[:, 0, 1, None] * e1
        v = P[:, 1, 0, None] * e0 + P[:, 1, 1, None] * e1
        x[zero] = u[k]
        out[:, k] = x
    return out


def _shift(y, D, dt):
    """y(t - D) along axis 1 by linear interpolation (holding the first sample before the start)."""
    s = D / dt
    m = int(math.floor(s))
    f = s - m
    N = y.shape[1]
    idx = np.arange(N)
    a = y[:, np.clip(idx - m, 0, N - 1)]
    b = y[:, np.clip(idx - m - 1, 0, N - 1)]
    return (1 - f) * a + f * b


def fit_from_log(t, target_q, actual_q, max_dead=0.200, max_tau=0.080):
    """Fit dead time and filter tau to a logged target/actual joint stream (both N x 6, sampled every control tick).

    Filtering and delaying commute, so the target is filtered once per candidate tau and then shifted for every
    candidate dead time. A coarse 2 ms grid is refined to 0.2 ms around its best point.
    -> {dead, tau, lag (= dead + 2 tau), residual_rad (rms over all joints)}
    """
    t = np.asarray(t, float)
    u = np.asarray(target_q, float)
    y = np.asarray(actual_q, float)
    dt = float(np.median(np.diff(t)))
    skip = int(math.ceil((max_dead + 5 * max_tau) / dt))      # ignore the start-up transient

    def search(taus, deads):
        F = _filter_many(u, taus, dt)
        best = (np.inf, None, None)
        for D in deads:
            r = np.sqrt(np.mean((_shift(F, D, dt)[:, skip:] - y[None, skip:]) ** 2, axis=(1, 2)))
            i = int(np.argmin(r))
            if r[i] < best[0]:
                best = (float(r[i]), float(taus[i]), float(D))
        return best

    r, tau, D = search(np.arange(0.0, max_tau + 1e-9, 0.002), np.arange(0.0, max_dead + 1e-9, 0.002))
    r, tau, D = search(np.clip(np.arange(tau - 0.003, tau + 0.0031, 0.0002), 0, None),
                       np.clip(np.arange(D - 0.003, D + 0.0031, 0.0002), 0, None))
    return {"dead": D, "tau": tau, "lag": D + 2 * tau, "residual_rad": r}
