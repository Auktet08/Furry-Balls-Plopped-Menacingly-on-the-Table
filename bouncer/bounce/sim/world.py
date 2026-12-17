"""One simulated episode: the ball is held, dropped onto the paddle, and the run ends `duration` s after the release
or on a loss. The control loop is the same ControlLoop that drives the real arm (bouncer/bounce/control/loop.py); only
its three plug-ins are simulated:

    ball source   SimCamera (bouncer/bounce/sim/camera.py): noisy, late, partly hidden frames of the sim ball
    backend       MuJoCoSimBackend (bouncer/bounce/sim/backend.py): the same guard, then the arm-response model
    clock         SimClock: wait_until(t) steps the physics to t instead of sleeping

Physics, every 0.5 ms step between control ticks:
    arm joints set kinematically from the backend's actual q (extrapolated with its qd inside the tick)
    -> analytic impact law against the paddle face -> drag on the ball -> MuJoCo steps the free ball
    -> the camera exposes a frame when one is due

Failure labels:
    missed paddle   the ball fell past the paddle without ever being hit
    walk-off        the ball left the paddle sideways after one or more bounces
    dead ball       the bounce died out (apex under 2 cm three times running, or chattering on the paddle)
    apex runaway    an apex over 60 cm
    period doubling survived, but the apex alternated high/low outside the band over the last 3 s
    apex low/high   survived, but the apex sat outside 20-30 cm over the last 3 s
A run passes when it survives `duration` s with every apex of the last 3 s inside 20-30 cm.
"""

import math

import mujoco
import numpy as np

from bouncer import scene
from bouncer.bounce.control.cycle_log import CycleLogger
from bouncer.bounce.control.loop import ControlLoop
from bouncer.bounce.sim.backend import MuJoCoSimBackend
from bouncer.bounce.sim.camera import SimCamera
from bouncer.bounce.sim.impact import collide, drag_coeff
from bouncer.geometry import rotation_about, tilt_matrix
from bouncer.robot.guard import GuardFlag

APEX_BAND = (0.20, 0.30)
PASS_WINDOW = 3.0          # s at the end of a run whose apexes must all be in the band
RUNAWAY_APEX = 0.60        # m
DEAD_APEX = 0.02           # m; three apexes below this running = dead ball
CHATTER_S = 0.05           # s; contacts closer than this count as chattering
LOST_BELOW = 0.10          # m below the nominal face: the ball is lost


class SimWorld:
    """The true world: the free ball, its impacts with the paddle, and the outcome. The arm's pose comes from the
    backend (its actual joint angles); the camera sees the ball."""

    def __init__(self, cfg, model, backend, camera, rng, record=False):
        """record: keep the ball position and arm joint angles at every control tick (video and viewer)."""
        self.cfg, self.m, self.backend, self.camera, self.rng = cfg, model, backend, camera, rng
        self.trace = {"t": [], "ball": [], "q": []} if record else None
        ph, dr = cfg.physics, cfg.drop
        self.d = mujoco.MjData(model)
        self.arm = scene.Arm(model)
        self.face = np.asarray(cfg.control.face_nominal, float)
        ball = model.body("ball").id
        self.ball = ball
        self.bq = model.jnt_qposadr[model.body_jntadr[ball]]
        self.bv = model.jnt_dofadr[model.body_jntadr[ball]]
        self.k_drag = drag_coeff(ph.cd, ph.rho, ph.ball_r)
        self.t = 0.0
        self.t_release = dr.t_settle
        self.t_end = dr.t_settle + cfg.duration
        self.p_release = self.face + [dr.dx, dr.dy, dr.height + ph.ball_r]
        self._res6 = np.zeros(6)
        # outcome bookkeeping
        self.bounces, self.apexes = [], []
        self.t_last_contact = None
        self.flight_top, self.rising, self.low_apex_run = None, False, 0
        self.outcome = None
        self.slip_total = np.eye(3)

    @property
    def done(self):
        return self.outcome is not None or self.t >= self.t_end

    def step_to(self, t_target):
        """Advance the physics to t_target in physics steps (the arm moves with the backend's latest q, qd)."""
        ph, m, d, arm = self.cfg.physics, self.m, self.d, self.arm
        q0, qd = self.backend.q_actual, self.backend.qd_actual
        t_tick = self.t
        while self.t < t_target - 1e-12 and self.outcome is None:
            t = self.t
            d.qpos[arm.qadr] = q0 + qd * (t - t_tick)
            d.qvel[arm.dadr] = qd
            held = t < self.t_release
            if held:
                d.qpos[self.bq:self.bq + 3] = self.p_release
                d.qpos[self.bq + 3:self.bq + 7] = [1, 0, 0, 0]
                d.qvel[self.bv:self.bv + 6] = 0
            mujoco.mj_step1(m, d)
            p, v = d.qpos[self.bq:self.bq + 3], d.qvel[self.bv:self.bv + 3]
            face_pos, face_R = d.site_xpos[arm.site], d.site_xmat[arm.site].reshape(3, 3)
            h_above = float(face_R[:, 2] @ (p - face_pos)) - ph.ball_r
            if not held:
                if h_above < 0.02:
                    self._resolve_contact(t, p, v, face_pos, face_R)
                d.xfrc_applied[self.ball, :3] = -self.k_drag * np.linalg.norm(v) * v
            mujoco.mj_step2(m, d)
            self.t = t + ph.dt
            p, v = d.qpos[self.bq:self.bq + 3], d.qvel[self.bv:self.bv + 3]
            self.camera.expose(self.t, p, v, h_above, self.t_last_contact)
            if not held:
                self._check_outcome(p, v)
        if self.trace is not None:
            self.trace["t"].append(self.t - self.t_release)
            self.trace["ball"].append(self.d.qpos[self.bq:self.bq + 3].copy())
            self.trace["q"].append(self.d.qpos[arm.qadr].copy())
        return self.t

    def _resolve_contact(self, t, p, v, face_pos, face_R):
        ph, d = self.cfg.physics, self.d
        mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_SITE, self.arm.site, self._res6, 0)
        v_in = v.copy()                                   # v is a view of d.qvel, overwritten below
        hit = collide(p.copy(), v.copy(), face_pos, face_R, self._res6[3:], self._res6[:3], ph.paddle_rc,
                      ph.ball_r, ph.paddle_radius, ph.e_n, ph.e_t)
        if hit is None:
            return
        p_new, v_new, info = hit
        d.qpos[self.bq:self.bq + 3] = p_new
        d.qvel[self.bv:self.bv + 3] = v_new
        offset = face_R.T @ (p_new - face_pos)
        self.bounces.append({"t": t - self.t_release, "p": p_new.tolist(), "offset": offset[:2].tolist(),
                             "v_in": v_in.tolist(), "v_out": v_new.tolist(),
                             "paddle_v": info["v_contact"].tolist()})
        dr = self.cfg.drop
        if dr.slip_deg_per_hit or dr.slip_sd_deg:         # grip slip: the face tips a little per hit
            tip = rotation_about(face_R[:, 1], math.radians(dr.slip_deg_per_hit + self.rng.normal(0, dr.slip_sd_deg))) \
                @ rotation_about(face_R[:, 0], math.radians(self.rng.normal(0, dr.slip_sd_deg)))
            self.backend.mount_tilt = tip @ self.backend.mount_tilt
            self.slip_total = tip @ self.slip_total
        if self.t_last_contact is not None and t - self.t_last_contact < CHATTER_S:
            self.low_apex_run += 1
        self.t_last_contact = t
        self.flight_top, self.rising = float(p_new[2]), True

    def _check_outcome(self, p, v):
        if self.rising and v[2] <= 0:                     # apex of this flight
            self.rising = False
            h = float(p[2]) - self.flight_top
            self.apexes.append({"t": self.t - self.t_release, "h": h, "z": float(p[2])})
            self.low_apex_run = self.low_apex_run + 1 if h < DEAD_APEX else 0
            if h > RUNAWAY_APEX:
                self.outcome = "apex runaway"
            elif self.low_apex_run >= 3:
                self.outcome = "dead ball"
        if self.outcome is None and p[2] < self.face[2] - LOST_BELOW:
            self.outcome = "missed paddle" if not self.bounces else "walk-off"


class SimClock:
    """The control loop's clock in simulation: waiting for a tick steps the world to it."""

    def __init__(self, world):
        self.world = world

    def now(self):
        return self.world.t

    def wait_until(self, t_due):
        return self.world.step_to(t_due)


def build_episode(cfg, logger=None, record=False):
    """Wire one simulated episode: world, camera, backend, clock and the control loop. -> (loop, world)."""
    rng = np.random.default_rng(cfg.seed)
    ctl = cfg.control
    model = scene.model_for(cfg.physics)
    mount_tilt = tilt_matrix(cfg.drop.tilt_bias_deg)
    # the arm starts at rest at the nominal pose, as the real arm does after its start-up move
    q_start = scene.start_q(model, ctl.face_nominal, ctl.handle_heading_deg, normal=mount_tilt @ [0.0, 0.0, 1.0])
    backend = MuJoCoSimBackend(ctl, cfg.arm, scene.Arm(model), q_start, rng, mount_tilt=mount_tilt)
    camera = SimCamera(cfg.camera, ctl.face_nominal, cfg.physics.g, rng)
    world = SimWorld(cfg, model, backend, camera, rng, record=record)
    if logger is None:
        logger = CycleLogger(capacity=int((cfg.drop.t_settle + cfg.duration) * ctl.loop.rate_hz) + 10)
    loop = ControlLoop(ctl, backend, camera, SimClock(world), logger)
    return loop, world


def run_episode(cfg, record=False):
    """-> (summary dict, log dict), and with record also the control loop's cycle arrays and the world trace."""
    loop, world = build_episode(cfg, record=record)
    envelope = scene.EnvelopeMonitor(scene.Arm(world.m), cfg.control.dt)
    loop.run(should_stop=lambda t: world.done,
             on_tick=lambda k, t: envelope.update(world.backend.q_actual, world.backend.qd_actual))
    cycles = loop.logger.arrays()
    summary = summarize(cfg, world, cycles, envelope)
    log = {"bounces": world.bounces, "apexes": world.apexes}
    return (summary, log, cycles, world.trace) if record else (summary, log)


def summarize(cfg, world, cycles, envelope):
    survived = world.outcome is None
    t_stop = min(world.t, world.t_end) - world.t_release
    last = [a["h"] for a in world.apexes if a["t"] >= cfg.duration - PASS_WINDOW]
    in_band = len(last) >= 3 and all(APEX_BAND[0] <= h <= APEX_BAND[1] for h in last)
    failure = None
    if not survived:
        failure = world.outcome
    elif not in_band:
        failure = label_off_band(last)
    flags = cycles["guard_flags"].astype(int)
    return {
        "pass": bool(survived and in_band), "survived": survived, "failure": failure,
        "survival_s": max(0.0, t_stop), "bounces": len(world.bounces),
        "apex_last3s": {"n": len(last), "mean": float(np.mean(last)) if last else None,
                        "min": float(min(last)) if last else None, "max": float(max(last)) if last else None},
        "impact_speed_ratio_median": impact_speed_ratio(world, cycles),
        "guard_ticks": {f.name.lower(): int(np.sum((flags & f) != 0)) for f in GuardFlag if f},
        "arm_clamp_ticks": world.backend.response.clamps,
        "envelope": envelope.summary(),
        "camera": {"frames": world.camera.n_frames, "hidden": world.camera.n_hidden,
                   "missing": world.camera.n_missing},
        "slip_tilt_end_deg": math.degrees(math.acos(min(1.0, (np.trace(world.slip_total) - 1) / 2))),
    }


def impact_speed_ratio(world, cycles):
    """Median over bounces of the paddle's actual upward speed at impact over alpha x the ball's incoming speed
    (1 = the paddle met the ball as the mirror law intends). alpha is the logged value at the contact."""
    if not world.bounces or not len(cycles["t"]):
        return None
    t_log = cycles["t"] - world.t_release
    ratios = []
    for b in world.bounces:
        i = min(int(np.searchsorted(t_log, b["t"])), len(t_log) - 1)
        alpha = cycles["alpha"][i]
        if alpha > 0 and b["v_in"][2] < 0:
            ratios.append(b["paddle_v"][2] / (alpha * -b["v_in"][2]))
    return float(np.median(ratios)) if ratios else None


def label_off_band(last):
    if len(last) < 3:
        return "dead ball"
    lo, hi = APEX_BAND
    diffs = np.sign(np.diff(last))
    alternating = np.mean(diffs[1:] * diffs[:-1] < 0) >= 0.8 if len(diffs) > 1 else False
    if alternating and (max(last) - min(last)) > 0.04:
        return "period doubling"
    return "apex low" if np.mean(last) < lo else "apex high" if np.mean(last) > hi else "apex off-band"


def fly(physics, p0, v0, duration):
    """Free flight of the sim ball (gravity + drag, MuJoCo stepping) from p0, v0. -> times, positions."""
    m = scene.model_for(physics)
    d = mujoco.MjData(m)
    ball = m.body("ball").id
    bq = m.jnt_qposadr[m.body_jntadr[ball]]
    bv = m.jnt_dofadr[m.body_jntadr[ball]]
    d.qpos[bq:bq + 3] = p0
    d.qvel[bv:bv + 3] = v0
    k_drag = drag_coeff(physics.cd, physics.rho, physics.ball_r)
    T, P = [0.0], [np.array(p0, float)]
    for i in range(int(round(duration / physics.dt))):
        v = d.qvel[bv:bv + 3]
        d.xfrc_applied[ball, :3] = -k_drag * np.linalg.norm(v) * v
        mujoco.mj_step(m, d)
        T.append((i + 1) * physics.dt)
        P.append(d.qpos[bq:bq + 3].copy())
    return np.array(T), np.array(P)
