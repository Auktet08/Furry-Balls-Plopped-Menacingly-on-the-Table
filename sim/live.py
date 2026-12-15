"""The live pipeline with the arm simulated: real ball points (sim/live_send.py) drive the mirror law, the
controller, the command-path model and the MuJoCo arm in a real-time 500 Hz loop.

    .venv/bin/python -m sim.live --mode ghost   --face-desk-from runs/<take>   # then: python -m sim.live_send replay
    .venv/bin/python -m sim.live --mode handoff --face-desk 0 0 0              # then: python -m sim.live_send live
    .venv/bin/mjpython -m sim.live --mode ghost ... --view                     # with the MuJoCo viewer (macOS)

The viewer is for watching only: its window stalls the loop ~0.2 s as it opens, and each sync (every VIEW_EVERY
ticks) costs ~1 ms. Measure loop timing without it.

Start the runner first, then the sender. It runs for --seconds (0: until Ctrl+C) and writes
sim/results/<stamp>-live-<mode>[-label]/: config.json, summary.json, episodes.json, ticks.npz (per tick: lateness
and compute time, s).

ghost    the sim paddle answers the real ball, which stays where the cameras put it (the MuJoCo ball is moved to the
         latest point; no physics). Afterwards each time the real ball came down through the contact height (the
         face at z_nom plus the ball radius) is scored against the sim paddle's actual motion: when the paddle
         passed z_nom rising, minus when the ball crossed (dt; the plan's gate is +/-10 ms), the paddle's height
         and sideways offset at the crossing, and its speed over alpha times the ball's (1 = as the law intends).
         The crossing comes from a free-g fit to the fall's frames. Both sides use the tracker's stamps, so a ghost
         run can't see the camera's glass-to-stamp latency: set --stamp-latency-ms from a measurement.
handoff  as ghost until a fall has ARC_MIN frames of its own and will land within the paddle's reach (the
         follow limit plus half the face); then a sim ball takes over from the fitted state (position and speed at
         that tick) and the sim camera model (noise, hidden window, latency) feeds the controller from it, as in
         sim/world.py. An episode ends on a loss or after RunConfig.duration s; real
         points are then ignored until the track goes stale, so one real drop makes one episode.

Desk frame -> robot frame: a shift only, axes kept (the desk-to-robot transform is measured in the lab). The desk
point --face-desk (m) goes to the paddle-face centre (RunConfig.face). --face-desk-from a take uses the take's
median impact point less the ball radius, so its real contacts land on the sim face.

Episodes: a track with no new point for STALE_S (as spike/events.py forgets a track) ends an episode. The mirror,
controller and bounce events start over, and the paddle's target eases back to the start pose over RESET_RAMP.

Loop: tick k is due at k x 2 ms on time.perf_counter; the loop sleeps to SPIN_S before the deadline, then spins. A
late tick runs at once, so the sim's tick count keeps the wall clock's time. Points read at a tick are available to
it. Recorded: tick lateness and compute time, transport delay (read time minus stamp), points read and lost.
"""

import argparse
import math
import socket
import time

import mujoco
import numpy as np

from sim import scene
from sim.camera import Camera, events
from sim.command_path import CommandPath
from sim.shaper import make as make_shaper
from sim.config import RunConfig
from sim.controller import ARC_MIN, EDGE_S, Controller, fit_parabola, predict_impact
from sim.impact import collide, drag_coeff
from sim.live_send import PORT, decode
from sim.mirror import Mirror
from sim.run import new_result_dir, write_json
from sim.world import APEX_BAND, PASS_WINDOW, model_for, stroke_design, tilt_matrix, working_q

STALE_S = 0.25          # s without a point: the track is lost and the episode ends
RESET_RAMP = 0.5        # s; the target eases back to the start pose over this long after an episode
SPIN_S = 0.0005         # s; the loop sleeps until this long before a tick is due, then spins
HANDOFF_MIN_H = 0.03    # m; the sim ball takes over only while the ball is at least this far above contact height
SCORE_MIN = 12          # frames of a fall needed to score its crossing (free-g fit)
MAX_EXTRAP = 0.10       # s; a crossing further past the fall's last frame isn't scored (the ball was caught)
VIEW_EVERY = 8          # ticks between viewer syncs (~60 Hz)


class LiveCamera(Camera):
    """The sim's camera fed with received points: push() queues one, poll() is the sim's (bounce events included).
    Desk -> robot by a shift only: face_desk goes to the face centre. After a handoff tick() exposes frames of the
    sim ball, as in the sim."""

    def __init__(self, cfg, face, g, rng, face_desk):
        super().__init__(cfg, face, g, rng)
        self.R_nom = self.R_true = np.eye(3)
        self.o_nom = self.o_true = np.asarray(face, float) - np.asarray(face_desk, float)

    def push(self, t_avail, stamp, p_desk):
        self.pending.append((t_avail, stamp, np.asarray(p_desk, float)))
        self.n_frames += 1


class Episode:
    def __init__(self, r, t):
        cfg, ph, cc = r.cfg, r.cfg.physics, r.cfg.command
        self.t_start = t
        self.mirror = Mirror(cfg.mirror, r.des, r.face[2], ph.ball_r, ph.g, cc.lag, ph.e_n)
        self.ctrl = Controller(cfg.controller, self.mirror, r.face, ph.ball_r, ph.g, lag=cc.lag, rng=r.rng,
                               stages=cfg.stages(), level_first=cfg.level_first())
        self.cam = LiveCamera(cfg.camera, r.face, ph.g, r.rng, r.face_desk)
        self.real = []                  # received frames (stamp, p), robot frame
        self.events = []
        self.ticks = []                 # (t, paddle x, y, z, paddle vz, commanded z)
        self.handoff = None             # {"t", "p", "v", "n_frames"} once the sim ball took over
        self.bounces, self.apexes = [], []
        self.outcome = None
        self.t_end = self.end = None
        self.t_last_contact, self.flight_top, self.rising, self.low_apex_run = None, None, False, 0


class Runner:
    """One tick at a time: tick(t, points) with points (t_avail, stamp, p_desk) read since the last tick."""

    def __init__(self, cfg, mode, face_desk, stamp_latency=0.0):
        if mode not in ("ghost", "handoff"):
            raise ValueError(f"unknown mode {mode!r}")
        if cfg.strategy != "mirror":
            raise ValueError("the live runner drives the mirror law (strategy 'mirror')")
        self.cfg, self.mode, self.stamp_latency = cfg, mode, stamp_latency
        ph, cc = cfg.physics, cfg.command
        self.rng = np.random.default_rng(cfg.seed)
        self.m, qcache = model_for(ph)
        self.d = mujoco.MjData(self.m)
        self.arm = scene.Arm(self.m)
        self.face = np.asarray(cfg.face, float)
        self.face_desk = np.asarray(face_desk, float)
        self.des = stroke_design(cfg)
        self.R_bias = tilt_matrix(cfg.drop.tilt_bias_deg)
        hd = cfg.handle_heading_deg
        self.h_t = None if hd is None else scene.heading_vec(hd)
        self.dt = cc.dt
        # a fall is handed off only if it lands this close to the working point: the follow limit plus half the
        # face (the 2 of 3 first handoffs of the replayed hand-paddle take fell 20 cm aside and tested nothing)
        self.reach = cfg.controller.follow_max + ph.paddle_radius / 2
        self.n_sub = int(round(cc.dt / ph.dt))
        self.k_drag = drag_coeff(ph.cd, ph.rho, ph.ball_r)
        ball = self.m.body("ball").id
        self.ball = ball
        self.bq = self.m.jnt_qposadr[self.m.body_jntadr[ball]]
        self.bv = self.m.jnt_dofadr[self.m.body_jntadr[ball]]
        self.ep = Episode(self, 0.0)
        p0 = self.face + [0.0, 0.0, self.ep.mirror.z_start]
        self.q_ik, _, _, _ = self.arm.ik(p0, self.R_bias @ [0.0, 0.0, 1.0], working_q(self.m, qcache, cfg.face, hd),
                                         h_target=self.h_t)
        self.cp = CommandPath(cc, self.q_ik, self.rng)
        self.shaper = make_shaper(cfg.controller, cc, p0, np.array([0.0, 0.0, 1.0]))   # None when off
        self.env = scene.EnvelopeMonitor(self.arm, self.dt)
        self.target = (p0, np.array([0.0, 0.0, 1.0]))
        self.ease = None                # (t, position, normal) the target eases from after an episode
        self.p_hold = self.face + [0.0, 0.0, 0.40]       # where the MuJoCo ball waits before the first point
        self.t_last_point = None
        self.wait_stale = False         # after a handoff episode: ignore real points until the track goes stale
        self.done = []                  # finished episodes, scored after the run (scoring stalls the loop)
        self.tick_times = None          # set by run(): per tick (lateness, compute), s
        self.n_points = self.n_ignored = 0
        self.z_cmd_range = [np.inf, -np.inf]

    # -- one control tick ------------------------------------------------------------------------------------
    def tick(self, t, points):
        ep = self.ep
        for t_av, stamp, p_desk in points:
            self.n_points += 1
            self.t_last_point = t_av
            if self.wait_stale or ep.handoff is not None:
                self.n_ignored += 1
                continue
            ep.cam.push(t_av, stamp - self.stamp_latency, p_desk)
            self.p_hold = ep.cam.to_robot(np.asarray(p_desk, float))
        if self.t_last_point is not None and t - self.t_last_point > STALE_S:
            if self.wait_stale:
                self.wait_stale = False
            elif ep.handoff is None and ep.real:
                self.end_episode(t, "track lost")
                ep = self.ep
        frames, evs = ep.cam.poll(t)
        if ep.handoff is None:
            ep.real += [(s, p) for _, s, p in frames]
        ep.events += evs
        ep.mirror.update(t, frames)
        ep.ctrl.update(t, frames, evs)
        if self.mode == "handoff" and ep.handoff is None and not self.wait_stale:
            self.try_handoff(t)
        p_t, n_t = self.eased(t, *ep.ctrl.target(t))
        if self.shaper is not None:
            p_t, n_t = self.shaper.step(p_t, n_t)
        self.target = (p_t, n_t)
        self.z_cmd_range = [min(self.z_cmd_range[0], p_t[2]), max(self.z_cmd_range[1], p_t[2])]
        self.q_ik, _, _, _ = self.arm.ik(p_t, self.R_bias @ n_t, self.q_ik, tol_p=1e-6, tol_r=1e-6, iters=10,
                                         h_target=self.h_t)
        q, qd = self.cp.step(self.q_ik)
        self.env.update(q, qd)                       # leaves the arm's kinematics at the actual q
        pos = self.arm.d.site_xpos[self.arm.site]
        ep.ticks.append((t, pos[0], pos[1], pos[2], self.env.v[2], p_t[2]))
        self.physics(t, q, qd)
        if ep.handoff is not None and (ep.outcome is not None or t + self.dt - ep.handoff["t"] >= self.cfg.duration):
            self.end_episode(t + self.dt, ep.outcome or "survived")
            self.wait_stale = True

    def eased(self, t, p, n):
        if self.ease is None:
            return p, n
        t0, p0, n0 = self.ease
        x = (t - t0) / RESET_RAMP
        if x >= 1:
            self.ease = None
            return p, n
        w = x * x * (3 - 2 * x)
        n = n0 + w * (n - n0)
        return p0 + w * (p - p0), n / np.linalg.norm(n)

    def try_handoff(self, t):
        """The sim ball takes over from the current fall's fit, once it has ARC_MIN frames, is still well above the
        contact height on its way down, and will land within the paddle's reach."""
        mi, g = self.ep.mirror, self.cfg.physics.g
        if mi.flight is None or len(mi.frames) < ARC_MIN or mi.next_frames:
            return
        T, P = [s for s, _ in mi.frames], [p for _, p in mi.frames]
        t0, cx, cy, cz = fit_parabola(T, P, g)
        s = t - t0
        p = np.array([cx[0] + cx[1] * s, cy[0] + cy[1] * s, cz[0] + cz[1] * s - 0.5 * g * s * s])
        v = np.array([cx[1], cy[1], cz[1] - g * s])
        if v[2] >= 0 or p[2] < mi.z_ball0 + HANDOFF_MIN_H:
            return
        land = predict_impact(T, P, mi.z_ball0, g)
        if land is None or np.linalg.norm(land[1] - self.face[:2]) > self.reach:
            return
        self.ep.handoff = {"t": t, "p": p.tolist(), "v": v.tolist(), "n_frames": len(mi.frames)}
        d, bq, bv = self.d, self.bq, self.bv
        d.qpos[bq:bq + 3] = p
        d.qpos[bq + 3:bq + 7] = [1, 0, 0, 0]
        d.qvel[bv:bv + 3] = v
        d.qvel[bv + 3:bv + 6] = 0
        self.ep.cam.next_t = t                       # the sim camera exposes from now on

    def physics(self, t_k, q, qd):
        """MuJoCo substeps, as sim/world.py run_loop: the arm set kinematically from the command path; the ball
        held at the latest real point, or free (after a handoff) with the impact law and drag."""
        ep, ph, m, d, arm = self.ep, self.cfg.physics, self.m, self.d, self.arm
        bq, bv, ball, site = self.bq, self.bv, self.ball, arm.site
        free = ep.handoff is not None and ep.outcome is None
        res6 = np.zeros(6)
        for s in range(self.n_sub):
            t = t_k + s * ph.dt
            d.qpos[arm.qadr] = q + qd * (s * ph.dt)
            d.qvel[arm.dadr] = qd
            if not free:
                d.qpos[bq:bq + 3] = self.p_hold
                d.qpos[bq + 3:bq + 7] = [1, 0, 0, 0]
                d.qvel[bv:bv + 6] = 0
                d.xfrc_applied[ball, :3] = 0
            mujoco.mj_step1(m, d)
            if free:
                p, v = d.qpos[bq:bq + 3], d.qvel[bv:bv + 3]
                pos, R = d.site_xpos[site], d.site_xmat[site].reshape(3, 3)
                h_above = float(R[:, 2] @ (p - pos)) - ph.ball_r
                if h_above < 0.02:
                    mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, site, res6, 0)
                    v_in = v.copy()
                    hit = collide(p.copy(), v.copy(), pos, R, res6[3:], res6[:3], ph.paddle_rc, ph.ball_r,
                                  ph.paddle_radius, ph.e_n, ph.e_t)
                    if hit is not None:
                        p_new, v_new, info = hit
                        d.qpos[bq:bq + 3] = p_new
                        d.qvel[bv:bv + 3] = v_new
                        ep.bounces.append({"t": t, "v_in": v_in.tolist(), "v_out": v_new.tolist(),
                                           "paddle_v": info["v_contact"].tolist()})
                        if ep.t_last_contact is not None and t - ep.t_last_contact < 0.05:
                            ep.low_apex_run += 1                 # chattering
                        ep.t_last_contact = t
                        ep.flight_top, ep.rising = float(p_new[2]), True
                d.xfrc_applied[ball, :3] = -self.k_drag * np.linalg.norm(v) * v
            mujoco.mj_step2(m, d)
            if not free:
                continue
            p, v = d.qpos[bq:bq + 3], d.qvel[bv:bv + 3]
            ep.cam.tick(t + ph.dt, p, v, h_above, ep.t_last_contact)
            if ep.rising and v[2] <= 0:
                ep.rising = False
                h = float(p[2]) - ep.flight_top
                ep.apexes.append({"t": t + ph.dt, "h": h})
                ep.low_apex_run = ep.low_apex_run + 1 if h < 0.02 else 0
                if h > 0.60:
                    ep.outcome = "apex runaway"
                elif ep.low_apex_run >= 3:
                    ep.outcome = "dead ball"
            if ep.outcome is None and p[2] < self.face[2] - 0.10:
                ep.outcome = "missed paddle" if not ep.bounces else "walk-off"
            if ep.outcome is not None:
                break

    # -- episodes ----------------------------------------------------------------------------------------------
    def end_episode(self, t, why):
        ep = self.ep
        if ep.real or ep.handoff is not None:
            ep.t_end, ep.end = t, why
            self.done.append(ep)
        self.ep = Episode(self, t)
        self.ease = (t, *self.target)

    def episodes(self):
        """The finished episodes, scored."""
        return [self.score(ep) for ep in self.done]

    def score(self, ep):
        t_end, why = ep.t_end, ep.end
        rec = {"t_start": ep.t_start, "t_end": t_end, "end": why, "frames": len(ep.real),
               "impact_events": sum(e["type"] == "impact" for e in ep.events), "predicted_contacts": len(ep.mirror.log),
               "commits": len(ep.ctrl.commits)}
        if ep.handoff is None:
            rec["crossings"] = ghost_crossings(ep, self.contact_height(), self.face[2] + self.cfg.mirror.z_nom)
        else:
            h = ep.handoff
            last = [a["h"] for a in ep.apexes if a["t"] >= t_end - PASS_WINDOW]
            survived = why == "survived"
            rec.update({"handoff": h, "survival_s": t_end - h["t"], "bounces": len(ep.bounces),
                        "outcome": why, "apexes": [a["h"] for a in ep.apexes],
                        "pass": bool(survived and len(last) >= 3
                                     and all(APEX_BAND[0] <= x <= APEX_BAND[1] for x in last))})
        return rec

    def contact_height(self):
        """Ball-centre height at contact with the face at z_nom."""
        return self.face[2] + self.cfg.mirror.z_nom + self.cfg.physics.ball_r


def fall_crossing(T, P, z_c):
    """Free-g fit to a fall's frames: (t, xy, vz) at its later crossing of z_c, or None."""
    t0 = T[0]
    s = T - t0
    A = np.stack([np.ones_like(s), s], 1)
    cx = np.linalg.lstsq(A, P[:, 0], rcond=None)[0]
    cy = np.linalg.lstsq(A, P[:, 1], rcond=None)[0]
    c = np.linalg.lstsq(np.stack([np.ones_like(s), s, s * s], 1), P[:, 2], rcond=None)[0]
    a, b, c0 = c[2], c[1], c[0] - z_c
    disc = b * b - 4 * a * c0
    if a >= 0 or disc < 0:
        return None
    u = (-b - math.sqrt(disc)) / (2 * a)
    return t0 + u, np.array([cx[0] + cx[1] * u, cy[0] + cy[1] * u]), b + 2 * a * u


def ghost_crossings(ep, z_c, z_face):
    """Each fall of the real ball through the contact height z_c, scored against the sim paddle (module doc).
    z_contact_mm: where the real contact that ended the fall was, above z_c. Far from 0 (a hand paddle), the mirror
    fits frames of two arcs as one flight around the contact, so those falls score the hand as much as the loop."""
    if len(ep.real) < SCORE_MIN or len(ep.ticks) < 2:
        return []
    T = np.array([s for s, _ in ep.real])
    P = np.array([p for _, p in ep.real])
    tk = np.array(ep.ticks)
    imps = [e for e in ep.events if e["type"] == "impact"]
    edges = [-np.inf] + [e["t"] for e in imps] + [np.inf]
    z_real = [e["p"][2] for e in imps] + [None]          # the real contact that ends each stretch, if any
    out = []
    for a, b, z_r in zip(edges[:-1], edges[1:], z_real):
        m = (T > a + EDGE_S) & (T < b - EDGE_S)
        Ts, Ps = T[m], P[m]
        if len(Ts) < SCORE_MIN:
            continue
        k = int(np.argmax(Ps[:, 2]))
        fall = (np.arange(len(Ts)) > k) & (Ps[:, 2] < Ps[k, 2] - 0.01)
        if fall.sum() < SCORE_MIN or Ps[k, 2] < z_c + 0.02:
            continue
        r = fall_crossing(Ts[fall], Ps[fall], z_c)
        if r is None or r[0] > Ts[fall][-1] + MAX_EXTRAP or r[0] > tk[-1, 0]:
            continue
        t_c, xy, vz = r
        pz = np.interp(t_c, tk[:, 0], tk[:, 3])
        pv = np.interp(t_c, tk[:, 0], tk[:, 4])
        pxy = np.array([np.interp(t_c, tk[:, 0], tk[:, 1]), np.interp(t_c, tk[:, 0], tk[:, 2])])
        near = min(ep.mirror.log, key=lambda x: abs(x["t_hit"] - t_c), default=None)
        if near is not None and abs(near["t_hit"] - t_c) > 0.05:
            near = None
        alpha = None if near is None else near["alpha"]
        out.append({"t": float(t_c), "frames": int(fall.sum()), "v_ball": float(-vz),
                    "z_contact_mm": None if z_r is None else 1000 * float(z_r - z_c),
                    "dt_ms": paddle_lag_ms(tk, z_face, t_c), "dz_mm": 1000 * float(pz - z_face),
                    "xy_mm": 1000 * float(np.linalg.norm(xy - pxy)), "v_paddle": float(pv),
                    "alpha": alpha, "speed_ratio": float(pv / (alpha * -vz)) if alpha else None,
                    "pred_err_ms": None if near is None else 1000 * float(t_c - near["t_hit"])})
    return out


def paddle_lag_ms(tk, z_face, t_c, window=0.1):
    """When the paddle face passed z_face rising, nearest t_c (within window), minus t_c, ms; None if it didn't."""
    t, z = tk[:, 0], tk[:, 3] - z_face
    i = np.nonzero((z[:-1] < 0) & (z[1:] >= 0))[0]
    if not len(i):
        return None
    tp = t[i] + (t[i + 1] - t[i]) * (-z[i]) / (z[i + 1] - z[i])
    j = int(np.argmin(np.abs(tp - t_c)))
    return 1000 * float(tp[j] - t_c) if abs(tp[j] - t_c) <= window else None


# -- the real-time loop ----------------------------------------------------------------------------------------
class UdpSource:
    """Non-blocking reader of sim/live_send.py's datagrams on 127.0.0.1:port."""

    def __init__(self, port=PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)

    def drain(self):
        out = []
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return out
            m = decode(data)
            if m is not None:
                out.append(m)

    def close(self):
        self.sock.close()


def wait_until(due, clock=time.perf_counter, sleep=time.sleep):
    while True:
        now = clock()
        left = due - now
        if left <= 0:
            return now
        if left > SPIN_S:
            sleep(left - SPIN_S)


def run(runner, source, seconds, clock=time.perf_counter, sleep=time.sleep, viewer=None):
    """Tick the runner every control period of `clock` for `seconds` (0: until Ctrl+C). -> loop statistics."""
    dt = runner.dt
    T0 = clock()
    late, cost, delay = [], [], []
    last_seq, lost = None, 0
    k = 0
    try:
        while not seconds or k * dt < seconds:
            now = wait_until(T0 + k * dt, clock, sleep)
            pts = []
            for seq, stamp, p in source.drain():
                if last_seq is not None and seq > last_seq + 1:
                    lost += seq - last_seq - 1
                last_seq = seq
                delay.append(now - stamp)
                pts.append((k * dt, stamp - T0, p))
            runner.tick(k * dt, pts)
            if viewer is not None and k % VIEW_EVERY == 0:
                if not viewer.is_running():
                    break
                viewer.sync()
            late.append(now - (T0 + k * dt))
            cost.append(clock() - now)
            k += 1
    except KeyboardInterrupt:
        pass
    runner.end_episode(k * dt, "run ended")
    runner.tick_times = np.array([late, cost])
    return {"ticks": k, "seconds": k * dt, "tick_late_ms": ms_stats(late), "tick_compute_ms": ms_stats(cost),
            "ticks_late_over_1ms": int(np.sum(np.array(late) > 0.001)),
            "ticks_late_over_2ms": int(np.sum(np.array(late) > 0.002)),
            "transport_delay_ms": ms_stats(delay), "points_read": len(delay), "points_lost": lost}


def ms_stats(x):
    if not len(x):
        return None
    x = 1000 * np.asarray(x)
    return {"p50": float(np.median(x)), "p99": float(np.percentile(x, 99)), "max": float(x.max())}


CLEAN_MM = 20           # a fall is "clean" when its real contact was within this of the contact height


def summarize(runner, loop):
    eps = runner.episodes()
    out = {"mode": runner.mode, "loop": loop, "points": runner.n_points, "points_ignored": runner.n_ignored,
           "episodes": len(eps), "face_desk": runner.face_desk.tolist(),
           "stamp_latency_ms": 1000 * runner.stamp_latency,
           "z_cmd_range_from_start_mm": [1000 * (z - runner.face[2] - runner.ep.mirror.z_start)
                                         for z in runner.z_cmd_range], "envelope": runner.env.summary()}
    cr = [c for e in eps for c in e.get("crossings", [])]
    if cr:
        clean = [c for c in cr if c["z_contact_mm"] is not None and abs(c["z_contact_mm"]) <= CLEAN_MM]
        out["ghost"] = {"all": crossing_stats(cr), f"clean (real contact within {CLEAN_MM} mm)": crossing_stats(clean)}
    ho = [e for e in eps if "handoff" in e]
    if ho:
        outcomes = sorted({e["outcome"] for e in ho})
        out["handoff"] = {"episodes": len(ho), "passed": sum(e["pass"] for e in ho),
                          "outcomes": {o: sum(e["outcome"] == o for e in ho) for o in outcomes},
                          "survival_s_median": float(np.median([e["survival_s"] for e in ho])),
                          "bounces_median": float(np.median([e["bounces"] for e in ho]))}
    return out


def crossing_stats(cr):
    if not cr:
        return None
    dts = np.array([c["dt_ms"] for c in cr if c["dt_ms"] is not None])
    ratios = [c["speed_ratio"] for c in cr if c["speed_ratio"] is not None]
    pe = [c["pred_err_ms"] for c in cr if c["pred_err_ms"] is not None]
    return {"crossings": len(cr), "paddle_crossed": int(len(dts)),
            "dt_ms_median": float(np.median(dts)) if len(dts) else None,
            "dt_ms_p10_p90": np.percentile(dts, [10, 90]).tolist() if len(dts) else None,
            "within_10ms": float(np.mean(np.abs(dts) <= 10)) if len(dts) else None,
            "xy_mm_median": float(np.median([c["xy_mm"] for c in cr])),
            "speed_ratio_median": float(np.median(ratios)) if ratios else None,
            "pred_err_ms_median": float(np.median(pe)) if pe else None}


def face_desk_from(take, ball_r):
    """A take's median impact point (desk frame) less the ball radius: the face centre its contacts imply."""
    T, P = events.read_track(str(take))
    imp = [e["p"] for e in events.run_events(T, P) if e["type"] == "impact"]
    if not imp:
        raise SystemExit(f"{take}: no impacts, give --face-desk")
    return (np.median(np.array(imp), 0) - [0.0, 0.0, ball_r]).tolist()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--mode", choices=("ghost", "handoff"), required=True)
    ap.add_argument("--seconds", type=float, default=60.0, help="run time, s (0: until Ctrl+C)")
    ap.add_argument("--port", type=int, default=PORT)
    fd = ap.add_mutually_exclusive_group()
    fd.add_argument("--face-desk", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="desk point that goes to the paddle-face centre, m (default 0 0 0: the board centre)")
    fd.add_argument("--face-desk-from", metavar="TAKE", help="a take's median impact point less the ball radius")
    ap.add_argument("--stamp-latency-ms", type=float, default=0.0,
                    help="glass-to-stamp latency taken off every stamp (measured on the cameras)")
    ap.add_argument("--config", help="a RunConfig JSON (default: the sim's defaults)")
    ap.add_argument("--label", default="")
    ap.add_argument("--view", action="store_true", help="MuJoCo viewer (macOS: run with .venv/bin/mjpython)")
    a = ap.parse_args()
    cfg = RunConfig.load(a.config) if a.config else RunConfig()
    face_desk = face_desk_from(a.face_desk_from, cfg.physics.ball_r) if a.face_desk_from else (a.face_desk or [0, 0, 0])
    runner = Runner(cfg, a.mode, face_desk, a.stamp_latency_ms / 1000)
    source = UdpSource(a.port)
    viewer = None
    if a.view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(runner.m, runner.d)
    print(f"{a.mode}: listening on 127.0.0.1:{a.port}, desk {np.round(face_desk, 3).tolist()} -> face "
          f"{cfg.face}; {'until Ctrl+C' if not a.seconds else f'{a.seconds:.0f} s'}")
    try:
        loop = run(runner, source, a.seconds, viewer=viewer)
    finally:
        source.close()
        if viewer is not None:
            viewer.close()
    out = new_result_dir(f"live-{a.mode}" + (f"-{a.label}" if a.label else ""))
    cfg.save(out / "config.json")
    summary = summarize(runner, loop)
    summary["source"] = a.face_desk_from or "live / given face point"
    write_json(out / "summary.json", summary)
    write_json(out / "episodes.json", runner.episodes())
    np.savez(out / "ticks.npz", late_s=runner.tick_times[0], compute_s=runner.tick_times[1])
    print(out)
    print({k: summary[k] for k in ("loop", "episodes", "ghost", "handoff") if k in summary})


if __name__ == "__main__":
    main()
