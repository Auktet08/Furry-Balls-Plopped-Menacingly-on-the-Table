"""Per-bounce events from the 3D track (plan R9): impact time, apex height, lateral drift.

    python -m bouncer events runs/<track3d take> [...]     # offline, from a take's track.csv

Feed BounceEvents.add(t, p) with accepted 3D points (desk frame, metres, Z up) in time order. It returns events as
they become known, one commitment each (no re-planning):

  impact  emitted once the rising arc has ARC_MIN points past the contact.
          t      impact time: where the falling arc's z-parabola meets the rising arc's (as ball_bounce.py
                 impact_between); the lowest point's time if there is no usable falling arc
          p      ball position at impact (falling arc fit; rising arc fit if there is no falling arc)
          v_in, v_out   velocities from the two fits at t (v_in None without a falling arc). The rising fit here
                 has gravity fixed at G (fit_fixed_g), since it has only ~ARC_MIN points; the falling fit is free.
          period time since the previous impact (None for the first, or after a lost ball)
          dxy    impact position minus the previous impact's, x and y (lateral drift per bounce)
  apex    emitted on the first point where the rising arc's fit says v_z <= 0.
          t, z   apex time and height (desk frame), h = z minus the impact's z
          v_xy   horizontal velocity of the arc (lateral drift rate), from the same fit
          release {t, p, v}: the ball's free-flight start, for launching a sim ball in hindsight. A hand carries
                 the ball up for 30-60 ms (longer than EDGE_S), so leading rising points that sit more than
                 TRIM_M off a fixed-gravity (G) parabola are dropped, then x, y are fitted as lines and z as
                 that parabola. Known only at the apex, so it's for replay, not control. (2026-12-13: with it,
                 a G-only sim stays within ~2 mm (median) of the real ball 200 ms after impact; launched from
                 the impact event's v_out it was 24 mm, up to 100 mm on hand-carried bounces.)

Method, minimal on purpose (plan R7/R9: a least-squares parabola per arc, gravity left free so it absorbs most of the
drag; no Kalman filter, no drag model):
  - Segmentation by hysteresis on z: a bounce is the lowest point after the ball has fallen DROP_M from the arc's
    top, confirmed when z climbs RISE_M back above it. A gap over ARC_GAP forgets everything (lost ball).
  - Arc fits skip points within EDGE_S of the lowest point (contact, the hand or paddle carrying the ball).
  - `t_emit` on every event is the time of the point that produced it, so t_emit - t is the event's lag.
"""

import argparse
import json
import os

import numpy as np

DROP_M = 0.03     # the ball must fall this far from the arc's top before a low point counts as a bounce
RISE_M = 0.010    # ...and climb this far back above the low point to confirm it
EDGE_S = 0.012    # s; points this close to the low point stay out of both arc fits (same as ball_bounce.py)
ARC_MIN = 6       # points on an arc before it is fitted (~50 ms at 120 fps)
ARC_GAP = 0.25    # s; a longer gap between points resets (ball lost). Was 0.10 until 2026-12-13: racket-hidden contacts
                  # last 104-168 ms, and each reset lost 1-7 bounces (whole stretches with no events)
MATCH_S = 0.03    # s; the two arcs' crossing must be this close to the low point, else use the low point
G = 9.81          # m/s^2; only for the release fit below
TRIM_M = 0.003    # m; a leading rising point this far off the fixed-gravity fit is still in the hand


def fit(T, P):
    """Quadratic fit of each axis against t (t measured from T[0]). -> (t0, coeffs 3x3, rms residual m)."""
    t0 = T[0]
    C = np.polyfit(T - t0, P, 2)                     # shape (3, 3): row = power (2, 1, 0), column = axis
    res = P - np.stack([np.polyval(C[:, k], T - t0) for k in range(3)], 1)
    return t0, C, float(np.sqrt(np.mean(res ** 2)))


def at(f, t):
    t0, C, _ = f
    return np.array([np.polyval(C[:, k], t - t0) for k in range(3)])


def vel(f, t):
    t0, C, _ = f
    return np.array([2 * C[0, k] * (t - t0) + C[1, k] for k in range(3)])


def fit_fixed_g(T, P):
    """Like fit(), but z is a parabola with gravity fixed at G and x, y are straight lines: two unknowns per axis
    instead of three. Used for the rising arc at the impact event, where only ~ARC_MIN points exist: with gravity
    left free there, v_out scattered +/-0.3-0.5 m/s (2026-12-13, racket and hand takes, against the release fit);
    fixed, the scatter fell 3-4x."""
    t0 = T[0]
    tt = T - t0
    A = np.stack([tt, np.ones_like(tt)], 1)
    C = np.zeros((3, 3))
    for k in range(3):
        y = P[:, k] + (G / 2 * tt * tt if k == 2 else 0)
        C[1:, k] = np.linalg.lstsq(A, y, rcond=None)[0]
    C[0, 2] = -G / 2
    res = P - np.stack([np.polyval(C[:, k], tt) for k in range(3)], 1)
    return t0, C, float(np.sqrt(np.mean(res ** 2)))


def crossing(fa, fb, t_guess, t_hi=None, t_lo=None):
    """Time where the falling fit fa and the rising fit fb have the same z, with fa going down and fb going up,
    nearest t_guess. Searched from t_lo - MATCH_S to t_hi + MATCH_S (t_lo: the last falling point used in fa;
    t_hi: the first rising point), so a contact hidden from the cameras (racket in the way: 70-95 ms gaps,
    2026-12-13) is still found, whether the low point is the last point before the gap or the first after it."""
    def absz(f):
        t0, C, _ = f                                  # z(t) = a (t - t0)^2 + b (t - t0) + c, expanded in t
        a, b, c = C[:, 2]
        return np.array([a, b - 2 * a * t0, a * t0 ** 2 - b * t0 + c])
    # shift times to t_guess for numerical sanity (absolute stamps are ~1e6 s)
    fa2 = (fa[0] - t_guess, fa[1], fa[2])
    fb2 = (fb[0] - t_guess, fb[1], fb[2])
    r = np.roots(absz(fa2) - absz(fb2))
    hi = (t_hi - t_guess if t_hi is not None else 0.0) + MATCH_S
    lo = min(t_lo - t_guess if t_lo is not None else 0.0, 0.0) - MATCH_S
    r = [x.real for x in np.atleast_1d(r) if abs(x.imag) < 1e-9 and lo < x.real < hi
         and vel(fa, t_guess + x.real)[2] < 0 < vel(fb, t_guess + x.real)[2]]
    return t_guess + min(r, key=abs) if r else None


def release(rise):
    """Free-flight start of a rising arc: see `release` in the module docstring. -> {t, p, v, dropped}."""
    T = np.array([r[0] for r in rise])
    P = np.array([r[1] for r in rise])

    def fixg(tt, z):                                 # z = c + b t - G/2 t^2
        A = np.stack([np.ones_like(tt), tt], 1)
        return np.linalg.lstsq(A, z + G / 2 * tt * tt, rcond=None)[0]

    k = 0
    while len(T) - k > ARC_MIN:
        c, _ = fixg(T[k:] - T[k], P[k:, 2])
        if abs(P[k, 2] - c) <= TRIM_M:
            break
        k += 1
    tt = T[k:] - T[k]
    c, b = fixg(tt, P[k:, 2])
    Cxy = np.polyfit(tt, P[k:, :2], 1)
    return {"t": float(T[k]), "p": [*map(float, Cxy[1]), float(c)], "v": [*map(float, Cxy[0]), float(b)],
            "dropped": k}


class BounceEvents:
    def __init__(self):
        self.reset()
        self.last_impact = None                       # previous impact event (for period and dxy)

    def reset(self):
        self.pts = []          # (t, p) since the last confirmed bounce's low point (inclusive of the rising part)
        self.fall = None       # fit of the arc before the current low point (the falling arc), if any
        self.top = None        # highest z seen since the last bounce
        self.low = None        # (t, p) lowest point since the ball fell DROP_M from the top
        self.pending = None    # confirmed bounce waiting for ARC_MIN rising points: (t_low, p_low, fall_fit)
        self.rise_t0 = None    # first time of the rising arc (low point + EDGE_S)
        self.apex_done = False

    def add(self, t, p):
        p = np.asarray(p, float)
        out = []
        if self.pts and t - self.pts[-1][0] > ARC_GAP:
            self.reset()
            self.last_impact = None
        self.pts.append((t, p))
        z = p[2]
        if self.top is None or z > self.top:
            self.top = z
        if self.top - z >= DROP_M and (self.low is None or z < self.low[1][2]):
            self.low = (t, p)
        # bounce confirmed: z back up RISE_M above the low point
        if self.low is not None and z - self.low[1][2] >= RISE_M:
            tl, pl = self.low
            fall = [(ti, pi) for ti, pi in self.pts
                    if ti < tl - EDGE_S and (self.rise_t0 is None or ti >= self.rise_t0)]
            ff = fit(*map(np.array, zip(*fall))) if len(fall) >= ARC_MIN else None
            self.pending = (tl, pl, ff, fall[-1][0] if fall else None)
            self.pts = [(ti, pi) for ti, pi in self.pts if ti >= tl]
            self.rise_t0 = tl + EDGE_S
            self.top, self.low, self.apex_done = z, None, False
        rise = [(ti, pi) for ti, pi in self.pts if self.rise_t0 is not None and ti >= self.rise_t0]
        if len(rise) < ARC_MIN:
            return out
        fr = fit(*map(np.array, zip(*rise)))
        if self.pending is not None:
            out.append(self._impact(fit_fixed_g(*map(np.array, zip(*rise))), t))
        if not self.apex_done and vel(fr, t)[2] <= 0:
            self.apex_done = True
            t0, C, rms = fr
            a, b = C[0, 2], C[1, 2]
            ta = t0 - b / (2 * a) if a < 0 else t
            za = float(at(fr, ta)[2])
            imp = self.last_impact
            out.append({"type": "apex", "t": float(ta), "z": za, "release": release(rise),
                        "h": None if imp is None else za - float(imp["p"][2]),
                        "v_xy": vel(fr, ta)[:2].tolist(), "g_fit": float(2 * a), "rms_m": rms,
                        "n": len(rise), "t_emit": float(t)})
        return out

    def _impact(self, fr, t_now):
        tl, pl, ff, t_last_fall = self.pending
        self.pending = None
        ti = crossing(ff, fr, tl, fr[0], t_last_fall) if ff is not None else None
        ti = tl if ti is None else ti
        p = at(ff if ff is not None else fr, ti)
        prev = self.last_impact
        ev = {"type": "impact", "t": float(ti), "p": p.tolist(),
              "v_in": None if ff is None else vel(ff, ti).tolist(), "v_out": vel(fr, ti).tolist(),
              "period": None if prev is None else float(ti - prev["t"]),
              "dxy": None if prev is None else (p[:2] - np.array(prev["p"][:2])).tolist(),
              "t_low": float(tl), "z_low": float(pl[2]), "fall_rms_m": None if ff is None else ff[2],
              "t_emit": float(t_now)}
        self.last_impact = ev
        return ev


def read_track(run):
    d = np.genfromtxt(os.path.join(run, "track.csv"), delimiter=",", names=True)
    if "ok" in d.dtype.names:
        d = d[d["ok"] == 1]
    return d["t"], np.stack([d["x"], d["y"], d["z"]], 1)


def run_events(T, P):
    be, evs = BounceEvents(), []
    for t, p in zip(T, P):
        evs += be.add(t, p)
    return evs


def summarize_events(evs):
    imp = [e for e in evs if e["type"] == "impact"]
    apx = [e for e in evs if e["type"] == "apex"]
    med = lambda xs: float(np.median(xs)) if len(xs) else None
    per = [e["period"] for e in imp if e["period"] is not None]
    dxy = np.array([e["dxy"] for e in imp if e["dxy"] is not None]).reshape(-1, 2)
    h = [e["h"] for e in apx if e["h"] is not None]
    vxy = np.array([e["v_xy"] for e in apx]).reshape(-1, 2)
    return {
        "impacts": len(imp), "apexes": len(apx),
        "impact_lag_ms_median": med([1000 * (e["t_emit"] - e["t"]) for e in imp]),
        "apex_lag_ms_median": med([1000 * (e["t_emit"] - e["t"]) for e in apx]),
        "period_s_median": med(per), "period_s_sd": float(np.std(per)) if len(per) > 1 else None,
        "apex_h_m_median": med(h), "apex_h_m_range": [float(min(h)), float(max(h))] if h else None,
        "drift_mm_per_bounce_median": med(1000 * np.linalg.norm(dxy, axis=1)) if len(dxy) else None,
        "v_xy_mm_s_median": med(1000 * np.linalg.norm(vxy, axis=1)) if len(vxy) else None,
        "g_fit_median": med([e["g_fit"] for e in apx]),
        "impacts_without_falling_arc": sum(e["v_in"] is None for e in imp),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer events", description=__doc__.split("\n\n")[0])
    ap.add_argument("runs", nargs="+", help="track3d take folders (with track.csv)")
    ap.add_argument("-v", action="store_true", help="print every event")
    a = ap.parse_args(argv)
    for run in a.runs:
        evs = run_events(*read_track(run))
        if a.v:
            for e in evs:
                print({k: (round(v, 4) if isinstance(v, float) else
                           [round(x, 4) for x in v] if isinstance(v, list) else v) for k, v in e.items()})
        print(os.path.basename(run.rstrip("/")), json.dumps(summarize_events(evs), indent=1))


if __name__ == "__main__":
    main()
