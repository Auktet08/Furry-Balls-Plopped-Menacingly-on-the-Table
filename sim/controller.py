"""The bounce controller: a vertical motion, plus camera trims switched on stage by stage.

The vertical motion is the mirror law (sim/mirror.py, the default strategy) or, for the rhythm baseline, the
open-loop stroke. The trims below were built for the rhythm; stages 2-4 run unchanged on top of the mirror.

Stages are added only after the stage before them is shown to fail in sim (sim/README.md records each one):
  1  the vertical motion: the mirror law, or the rhythm's open-loop stroke (always on)
  2  follow sideways: the paddle's horizontal set point moves toward the predicted impact point, rate-limited
     (a smooth cosine move whose mean speed is at most follow_speed)
  3  reflection-law tilt: the face normal along normalize(v_out - v_in), v_in the predicted incoming velocity and
     v_out straight up at the designed launch speed, scaled by tilt_gain and clamped to tilt_max_deg
  4  integral term on impact-position error, added to the tilt: the error is this impact's position minus the
     previous one's (the drift per bounce, `dxy` of the impact event). With stage 3 sending the ball straight up,
     that drift is what a constant mount or TCP tilt error leaves, and the integral removes it over a few bounces.
     (An integral on the absolute position would oscillate: the ball's position integrates the tilt already.)
  5  timing trim with per-bounce fallback: the predicted impact time is turned into the stroke phase the paddle
     will be at (commanded phase plus the command path's phase lag, from the controller's model of it). An error
     inside timing_band is trimmed by timing_gain; outside it, that bounce's stroke is timed from the prediction
     (the whole error is shifted out). The phase shift is blended in smoothly and finishes one command-path lag
     plus shift_margin before the predicted impact; its rate is capped at shift_rate_max times the stroke's own
     phase rate, and what doesn't fit is corrected on the next bounce. The first fall after a drop gets the same
     treatment.

One commitment per bounce: trims are computed once, at a commit point `commit_delay` s after the apex event
arrives (for the very first fall after a drop, once FIRST_MIN frames of the falling ball have arrived), and held
until the next commitment. The prediction behind a commitment is a parabola through the current flight's frames
seen so far, with gravity fixed at g (x, y straight lines): the later time the ball centre comes down to the
paddle's impact height, and where it is then.
"""

import math

import numpy as np

ARC_MIN = 6            # frames of the current flight needed for a prediction (as spike/events.py)
FIRST_MIN = 4          # ... for the first fall after a drop (it starts at rest, so fewer frames pin it down)
EDGE_S = 0.012         # s; frames this close after an impact are left out (contact, as spike/events.py)


def fit_parabola(T, P, g):
    """Fixed-g parabola through frames (T, P): x, y straight lines and z with gravity g, in time from T[0].
    -> (t0, cx, cy, cz), each c = (value at t0, speed): z(t) = cz[0] + cz[1] (t - t0) - g/2 (t - t0)^2."""
    T = np.asarray(T, float)
    P = np.asarray(P, float)
    t0 = T[0]
    tt = T - t0
    A = np.stack([np.ones_like(tt), tt], 1)
    cx = np.linalg.lstsq(A, P[:, 0], rcond=None)[0]
    cy = np.linalg.lstsq(A, P[:, 1], rcond=None)[0]
    cz = np.linalg.lstsq(A, P[:, 2] + 0.5 * g * tt * tt, rcond=None)[0]
    return t0, cx, cy, cz


def predict_impact(T, P, z_hit, g):
    """Fixed-g parabola through (T, P) -> (t_hit, xy_hit, v_hit) at the later crossing of z_hit, or None."""
    t0, cx, cy, cz = fit_parabola(T, P, g)
    tt = np.asarray(T, float) - t0
    a, b, c = -0.5 * g, cz[1], cz[0] - z_hit
    disc = b * b - 4 * a * c
    if disc < 0:
        return None
    s = (-b - np.sqrt(disc)) / (2 * a)
    if s < tt[-1]:
        return None
    return (t0 + s, np.array([cx[0] + cx[1] * s, cy[0] + cy[1] * s]),
            np.array([cx[1], cy[1], b - g * s]))


class Controller:
    """stroke: the paddle's vertical motion, the rhythm's Stroke or a sim.mirror.Mirror. Either gives z(t) (height
    offset from the working point), z_impact (the face's offset at impact) and v_out (the launch speed for the
    target apex). stages and level_first are given resolved (RunConfig.stages() and level_first() resolve them by
    strategy)."""

    def __init__(self, cfg, stroke, face, ball_r, g, lag=0.0, rng=None, *, stages, level_first):
        self.cfg, self.stroke, self.g, self.ball_r = cfg, stroke, g, ball_r
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self.lag = lag                         # the controller's model of the command path's total lag, s
        self.stages = set(stages)
        self.level_first = bool(level_first)
        if 5 in self.stages and not hasattr(stroke, "cmd_phase"):
            raise ValueError("stage 5 (timing trim) shifts the rhythm's stroke; the mirror law has none")
        self.face = np.asarray(face, float)
        self.normal = np.array([0.0, 0.0, 1.0])
        self.tilt_move = None                 # (t0, t1, from, to) of the current smooth tilt change
        self.frames = []                      # (stamp, p) of the current flight
        self.t_impact = None                  # latest impact event time
        self.pending_commit = None            # time of the next commitment
        self.first_done = False
        self.xy_goal = np.zeros(2)            # horizontal set point (offset from the working point)
        self.xy = np.zeros(2)
        self.xy_move = None                   # (t0, t1, from, to) of the current smooth move
        self.commits = []                     # one record per commitment
        self.skips = []                       # one record per commit attempt that returned without committing
        self.drift_sum = np.zeros(2)          # stage 4: summed per-bounce drift, m

    # -- inputs ------------------------------------------------------------------------------------------------
    def update(self, t, frames, events):
        """New camera frames and bounce events (robot frame), available at time t."""
        for _, stamp, p in frames:
            self.frames.append((stamp, p))
        for e in events:
            if e["type"] == "impact":
                self.t_impact = e["t"]
                if 4 in self.stages and e["dxy"] is not None:
                    self.drift_sum += e["dxy"]
                self.frames = [(s, p) for s, p in self.frames if s > e["t"] + EDGE_S]
            elif e["type"] == "apex":
                self.pending_commit = t + self.cfg.commit_delay
        if not self.first_done and self.t_impact is None and self.frames:
            # the first fall after a drop: commit once FIRST_MIN frames show the ball 1 cm below where it was held
            top = max(p[2] for _, p in self.frames)
            falling = [(s, p) for s, p in self.frames if p[2] < top - 0.01]
            if len(falling) >= FIRST_MIN:
                self.frames = falling
                self.first_done = True
                self.pending_commit = t
        if self.pending_commit is not None and t >= self.pending_commit:
            self.pending_commit = None
            self.commit(t)

    def impact_height(self):
        """Ball-centre height at the designed impact (rhythm: the paddle at its impact phase; mirror: z_nom)."""
        return self.face[2] + self.stroke.z_impact + self.ball_r

    def commit(self, t):
        if self.stages == {1}:
            return
        if len(self.frames) < (ARC_MIN if self.t_impact is not None else FIRST_MIN):
            self.skips.append({"t": t, "reason": "too few frames", "n_frames": len(self.frames)})
            return
        T = [s for s, _ in self.frames]
        P = [p for _, p in self.frames]
        pred = predict_impact(T, P, self.impact_height(), self.g)
        if pred is None:
            self.skips.append({"t": t, "reason": "no fit", "n_frames": len(T)})
            return
        t_hit, xy_hit, v_hit = pred
        if self.cfg.pred_err_t:                # tolerance study: impact time off by +/- pred_err_t
            t_hit += self.cfg.pred_err_t * self.rng.choice((-1.0, 1.0))
        if self.cfg.pred_err_x:                # ... and impact position off by pred_err_x, random direction
            a = self.rng.uniform(0, 2 * math.pi)
            xy_hit = xy_hit + self.cfg.pred_err_x * np.array([math.cos(a), math.sin(a)])
        rec = {"t": t, "t_hit": float(t_hit), "xy_hit": xy_hit.tolist(), "n_frames": len(T)}
        if 2 in self.stages:
            self.xy_goal = np.clip(xy_hit - self.face[:2], -self.cfg.follow_max, self.cfg.follow_max)
            dur = max(0.05, float(np.linalg.norm(self.xy_goal - self.xy)) / self.cfg.follow_speed)
            self.xy_move = (t, t + dur, self.xy.copy(), self.xy_goal.copy())
            rec["xy_goal"] = self.xy_goal.tolist()
        if 5 in self.stages:
            rec.update(self.retime(t, t_hit))
        if 3 in self.stages:
            if self.t_impact is None and self.level_first:
                goal = np.array([0.0, 0.0, 1.0])
            else:
                goal = self.reflection_normal(v_hit)
                if 4 in self.stages:
                    goal = self.clamp_tilt(goal + np.r_[-self.cfg.ki * self.drift_sum, 0.0])
            ang = math.degrees(math.acos(max(-1.0, min(1.0, float(goal @ self.normal)))))
            self.tilt_move = (t, t + max(0.05, ang / self.cfg.tilt_rate_deg), self.normal.copy(), goal)
            rec["normal"] = goal.tolist()
            rec["tilt_deg"] = math.degrees(math.acos(min(1.0, float(goal[2]))))
            rec["tilt_clamped"] = rec["tilt_deg"] >= self.cfg.tilt_max_deg - 1e-6
        self.commits.append(rec)

    def retime(self, t, t_hit):
        """Shift the stroke phase so the paddle is at its impact phase at t_hit."""
        st, des = self.stroke, self.stroke.des
        err = math.remainder(des.theta - st.lag_phase - st.cmd_phase(t_hit), 2 * math.pi)   # rad, + = paddle late
        in_band = abs(err) / des.omega <= self.cfg.timing_band
        d = self.cfg.timing_gain * err if in_band else err
        t1 = max(t + 0.05, t_hit - self.lag - self.cfg.shift_margin)
        # a cosine blend of d over (t, t1) peaks at pi/2 d / (t1 - t) rad/s on top of the stroke's own w; capped,
        # so the paddle never runs much faster than the stroke; what is left is corrected on the next bounce
        d_max = self.cfg.shift_rate_max * des.omega * (t1 - t) * 2 / math.pi
        d = max(-d_max, min(d_max, d))
        st.set_shift(st.shift_at(t_hit) + d, t, t1)
        return {"timing_err_pred_ms": 1000 * err / des.omega, "fallback": not in_band, "shift_rad": d}

    def reflection_normal(self, v_in):
        """Face normal that turns v_in into a vertical launch (mirror law), scaled and clamped."""
        v_out = np.array([0.0, 0.0, self.stroke.v_out])
        n = v_out - np.asarray(v_in, float)
        n /= np.linalg.norm(n)
        tilt = math.acos(min(1.0, n[2]))
        if tilt < 1e-12:
            return np.array([0.0, 0.0, 1.0])
        h = n[:2] / np.linalg.norm(n[:2])
        t = self.cfg.tilt_gain * tilt
        return self.clamp_tilt(np.array([h[0] * math.sin(t), h[1] * math.sin(t), math.cos(t)]))

    def clamp_tilt(self, n):
        n = n / np.linalg.norm(n)
        tilt = math.acos(min(1.0, n[2]))
        lim = math.radians(self.cfg.tilt_max_deg)
        if tilt <= lim:
            return n
        h = n[:2] / np.linalg.norm(n[:2])
        return np.array([h[0] * math.sin(lim), h[1] * math.sin(lim), math.cos(lim)])

    # -- output -------------------------------------------------------------------------------------------------
    def target(self, t):
        """Paddle-face target position and normal at time t."""
        if 2 in self.stages and self.xy_move is not None:
            t0, t1, a, b = self.xy_move
            w = 1.0 if t >= t1 else 0.5 * (1 - math.cos(math.pi * (t - t0) / (t1 - t0)))
            self.xy = a + w * (b - a)
        if 3 in self.stages and self.tilt_move is not None:
            t0, t1, a, b = self.tilt_move
            w = 1.0 if t >= t1 else 0.5 * (1 - math.cos(math.pi * (t - t0) / (t1 - t0)))
            n = a + w * (b - a)                  # close enough to a slerp for the few degrees involved
            self.normal = n / np.linalg.norm(n)
        return self.face + [self.xy[0], self.xy[1], self.stroke.z(t)], self.normal

