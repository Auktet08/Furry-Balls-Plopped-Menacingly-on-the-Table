"""One episode: the ball is dropped onto the paddle, and the run ends at `duration` s or on a loss.

Strategy "mirror" (default): the paddle waits at the mirror law's start pose and mirrors the ball from its first fit
(sim/mirror.py); the ball is released `drop.t_settle` s into the run. Strategy "rhythm": the stroke runs first and the
ball is released at the stroke phase the drop config asks for.

Per control tick (500 Hz):
    camera frames and bounce events available now -> controller -> paddle target pose
    -> inverse kinematics (converged) -> command-path model -> actual joint angles and speeds
Per physics step (0.5 ms, 4 per tick):
    arm joints set kinematically from the command path (extrapolated with its joint speeds inside the tick)
    -> analytic impact law against the paddle surface -> drag on the ball -> MuJoCo steps the free ball
    -> camera exposes a frame when one is due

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

from sim import scene
from sim.camera import Camera
from sim.command_path import CommandPath, frequency_response, split_lag
from sim.controller import Controller
from sim.impact import collide, drag_coeff
from sim.mirror import Mirror
from sim.shaper import make as make_shaper
from sim.stroke import Stroke, design, design_lowpeak, fall_time

APEX_BAND = (0.20, 0.30)
SKIP_REASONS = ("too few frames", "no fit")     # commit attempts that didn't commit
PASS_WINDOW = 3.0
_cache = {}


def model_for(physics):
    key = (physics.arm, physics.dt, physics.g, physics.ball_r, physics.ball_mass, physics.paddle_radius,
           physics.mount, physics.cell)
    if key not in _cache:
        m = scene.build_model(physics, physics.paddle_radius)
        _cache[key] = (m, {})
    return _cache[key]


def working_q(m, qcache, face, heading_deg=None):
    key = (tuple(face), heading_deg)
    if key not in qcache:
        qcache[key] = scene.best_ik(scene.Arm(m), face, heading_deg=heading_deg)
    return qcache[key]


def rot(axis, deg):
    """Rotation by deg about a unit axis."""
    a = math.radians(deg)
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def tilt_matrix(deg_xy):
    ax, ay = np.radians(deg_xy)
    Rx = np.array([[1, 0, 0], [0, math.cos(ax), -math.sin(ax)], [0, math.sin(ax), math.cos(ax)]])
    Ry = np.array([[math.cos(ay), 0, math.sin(ay)], [0, 1, 0], [-math.sin(ay), 0, math.cos(ay)]])
    return Ry @ Rx


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def stroke_design(cfg):
    ph, st = cfg.physics, cfg.stroke
    e = st.e_design if st.e_design is not None else ph.e_n
    des = design(st.apex, e, st.a_impact, ph.g, st.cd_design, ph.rho, ph.ball_r, ph.ball_mass)
    return design_lowpeak(des) if st.shape == "lowpeak" else des


def run_episode(cfg, record=False):
    """-> (summary dict, per-bounce list[, trace dict if record])."""
    ph, cc = cfg.physics, cfg.command
    rng = np.random.default_rng(cfg.seed)
    m, qcache = model_for(ph)
    d = mujoco.MjData(m)
    arm = scene.Arm(m)
    face = np.asarray(cfg.face, float)
    des = stroke_design(cfg)
    R_bias = tilt_matrix(cfg.drop.tilt_bias_deg)
    hd = cfg.handle_heading_deg
    h_t = None if hd is None else scene.heading_vec(hd)
    rhythm = cfg.strategy == "rhythm"
    if not rhythm and cfg.strategy != "mirror":
        raise ValueError(f"unknown strategy {cfg.strategy!r}")
    mirror = None if rhythm else Mirror(cfg.mirror, des, face[2], ph.ball_r, ph.g, cc.lag, ph.e_n)
    # the arm starts at rest on its first target (working point, or the mirror's start pose, with the TCP tilt
    # bias), so nothing jumps
    p0 = face if rhythm else face + [0.0, 0.0, mirror.z_start]
    q0, _, _, _ = arm.ik(p0, R_bias @ [0.0, 0.0, 1.0], working_q(m, qcache, cfg.face, hd), h_target=h_t)
    cp = CommandPath(cc, q0, rng)
    if not rhythm:
        return run_loop(cfg, rng, m, d, arm, face, des, R_bias, h_t, q0, cp, mirror, None, cfg.drop.t_settle, record)

    # the controller's model of the command path (the cell's lag with a nominal split) sets amplitude and phase
    Td_m, tau_m = split_lag(cc.lag, cfg.controller.model_dead_share)
    gain_m, lag_ph_m = frequency_response(des.freq, Td_m, tau_m)
    _, lag_ph_true = cp.frequency_response(des.freq)
    if cfg.stroke.shape == "lowpeak":
        stroke = Stroke(des, "lowpeak", 1.0, -des.omega * Td_m, cfg.stroke.ramp, tau_comp=tau_m)
        lag_ph_true = -des.omega * cp.Td - 2 * math.atan(des.omega * cp.tau) + 2 * math.atan(des.omega * tau_m)
    else:
        stroke = Stroke(des, cfg.stroke.shape, gain_m if cfg.stroke.amp_comp else 1.0, lag_ph_m, cfg.stroke.ramp)

    def true_phase(t):                      # phase the real paddle is at
        return stroke.cmd_phase(t) + lag_ph_true

    # drop: release so that the paddle's true phase at release is drop.phase, or else the phase that lands on time
    # (for the cue height if one is set), release_err late
    kd = drag_coeff(ph.cd, ph.rho, ph.ball_r) / ph.ball_mass
    dr = cfg.drop
    if dr.phase is None:
        h_cue = dr.height if dr.cue_height is None else dr.cue_height
        t_fall = fall_time(max(h_cue - des.z_impact, 1e-4), ph.g, kd)
        ph_rel = des.theta - des.omega * (t_fall - dr.release_err)
    else:
        ph_rel = dr.phase
    base = wrap(ph_rel - stroke.phase0 - lag_ph_true)
    t_rel = (base + 2 * math.pi * math.ceil((dr.t_settle * des.omega - base) / (2 * math.pi))) / des.omega
    return run_loop(cfg, rng, m, d, arm, face, des, R_bias, h_t, q0, cp, stroke, true_phase, t_rel, record)


def run_loop(cfg, rng, m, d, arm, face, des, R_bias, h_t, q0, cp, vertical, true_phase, t_rel, record):
    """The episode itself. vertical: the rhythm's Stroke (with true_phase, the paddle's true phase) or a Mirror
    (true_phase None). t_rel: the release time."""
    ph, cc, dr = cfg.physics, cfg.command, cfg.drop
    rhythm = cfg.strategy == "rhythm"
    mirror = None if rhythm else vertical
    ctrl = Controller(cfg.controller, vertical, face, ph.ball_r, ph.g, lag=cc.lag, rng=rng, stages=cfg.stages(),
                      level_first=cfg.level_first())
    cam = Camera(cfg.camera, face, ph.g, rng)
    dt_c = cc.dt
    env = scene.EnvelopeMonitor(arm, dt_c)
    p_rel = face + [dr.dx, dr.dy, dr.height + ph.ball_r]
    t_end = t_rel + cfg.duration

    ball = m.body("ball").id
    bq = m.jnt_qposadr[m.body_jntadr[ball]]
    bv = m.jnt_dofadr[m.body_jntadr[ball]]
    site = arm.site
    k_drag = drag_coeff(ph.cd, ph.rho, ph.ball_r)
    n_sub = int(round(dt_c / ph.dt))
    res6 = np.zeros(6)
    q_ik = q0.copy()
    shaper = None                          # made at the first tick, from the controller's first target
    rc = ph.paddle_rc

    bounces, apexes = [], []
    t_last_contact = None
    flight_top, rising = None, False
    low_apex_run = 0
    outcome, t = None, 0.0
    trace = {"t": [], "ball": [], "paddle": [], "q": [], "z_cmd": [], "clamps": []} if record else None
    ticks = [] if mirror is not None else None    # mirror runs: (t, z_cmd, actual TCP vz, clamp count) per tick
    ik_worst = 0.0
    gripped = ph.mount in ("hande", "clamp")
    # lever from the middle of the held part of the handle to the paddle's centre of mass, along the handle (face x)
    layout = scene.paddle_layout(ph.mount)
    lever = layout["com_z"] - layout["grip_z"]
    g_vec = np.array([0.0, 0.0, -ph.g])
    grip_peak, R_slip, a_f = 0.0, np.eye(3), np.zeros(3)

    tick = 0
    while outcome is None:
        t_k = tick * dt_c
        if t_k >= t_end:
            break
        frames, evs = cam.poll(t_k)
        if mirror is not None:
            mirror.update(t_k, frames)
        ctrl.update(t_k, frames, evs)
        p_t, n_t = ctrl.target(t_k)
        if shaper is None and tick == 0:
            shaper = make_shaper(cfg.controller, cc, p_t, n_t)
        if shaper is not None:
            p_t, n_t = shaper.step(p_t, n_t)
        q_ik, ep, _, _ = arm.ik(p_t, R_bias @ n_t, q_ik, tol_p=1e-6, tol_r=1e-6, iters=10, h_target=h_t)
        ik_worst = max(ik_worst, ep)
        q, qd = cp.step(q_ik)
        if record:
            trace["z_cmd"].append((t_k - t_rel, float(p_t[2])))
            trace["clamps"].append(cp.clamps)
        if ticks is not None:
            ticks.append((t_k - t_rel, float(p_t[2]), float(env.v[2]), cp.clamps))
        env.update(q, qd)
        if gripped:     # moment the paddle's weight and acceleration put on the grip (paddle as a point mass);
            # the acceleration is smoothed over ~10 ms, because the tick-to-tick difference carries the dead-time
            # jitter as spikes no paddle would follow
            a_f += (env.a - a_f) * min(1.0, dt_c / 0.010)
            hx = arm.d.site_xmat[site].reshape(3, 3)[:, 0]
            grip_peak = max(grip_peak, float(np.linalg.norm(
                np.cross(lever * hx, scene.PADDLE["mass"] * (a_f - g_vec)))))
        for s in range(n_sub):
            t = t_k + s * ph.dt
            d.qpos[arm.qadr] = q + qd * (s * ph.dt)
            d.qvel[arm.dadr] = qd
            held = t < t_rel
            if held:
                d.qpos[bq:bq + 3] = p_rel
                d.qpos[bq + 3:bq + 7] = [1, 0, 0, 0]
                d.qvel[bv:bv + 6] = 0
            mujoco.mj_step1(m, d)
            p = d.qpos[bq:bq + 3]
            v = d.qvel[bv:bv + 3]
            pos = d.site_xpos[site]
            R = d.site_xmat[site].reshape(3, 3)
            h_above = float(R[:, 2] @ (p - pos)) - ph.ball_r
            if not held and h_above < 0.02:
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, site, res6, 0)
                v_in = v.copy()                          # v is a view of d.qvel, overwritten below
                hit = collide(p.copy(), v.copy(), pos, R, res6[3:], res6[:3], rc, ph.ball_r, ph.paddle_radius,
                              ph.e_n, ph.e_t)
                if hit is not None:
                    p_new, v_new, info = hit
                    d.qpos[bq:bq + 3] = p_new
                    d.qvel[bv:bv + 3] = v_new
                    terr = wrap(true_phase(t) - des.theta) / des.omega if rhythm else None
                    off = R.T @ (p_new - pos)
                    bounces.append({"t": t - t_rel, "p": p_new.tolist(), "offset": off[:2].tolist(),
                                    "v_in": v_in.tolist(), "v_out": v_new.tolist(),
                                    "paddle_v": info["v_contact"].tolist(), "paddle_a": env.a.tolist(),
                                    "timing_err": terr})
                    if dr.slip_deg_per_hit or dr.slip_sd_deg:     # grip slip: the face tips a little per hit
                        tip = rot(R[:, 1], dr.slip_deg_per_hit + rng.normal(0, dr.slip_sd_deg)) @ \
                            rot(R[:, 0], rng.normal(0, dr.slip_sd_deg))
                        R_bias, R_slip = tip @ R_bias, tip @ R_slip
                    if t_last_contact is not None and t - t_last_contact < 0.05:
                        low_apex_run += 1                # chattering
                    t_last_contact = t
                    flight_top, rising = float(p_new[2]), True
            if not held:
                d.xfrc_applied[ball, :3] = -k_drag * np.linalg.norm(v) * v
            mujoco.mj_step2(m, d)
            t1 = t + ph.dt
            p = d.qpos[bq:bq + 3]
            v = d.qvel[bv:bv + 3]
            cam.tick(t1, p, v, h_above, t_last_contact)
            if record and s == 0:
                trace["t"].append(t1 - t_rel)
                trace["ball"].append(p.tolist())
                trace["paddle"].append(d.site_xpos[site].tolist())
                trace["q"].append(d.qpos[arm.qadr].tolist())
            if held:
                continue
            if rising and v[2] <= 0:                 # apex of this flight
                rising = False
                h = float(p[2]) - flight_top
                apexes.append({"t": t1 - t_rel, "h": h, "z": float(p[2])})
                low_apex_run = low_apex_run + 1 if h < 0.02 else 0
                if h > 0.60:
                    outcome = "apex runaway"
                elif low_apex_run >= 3:
                    outcome = "dead ball"
            if outcome is None and p[2] < face[2] - 0.10:
                outcome = "missed paddle" if not bounces else "walk-off"
            if outcome is not None:
                break
        tick += 1

    survived = outcome is None
    t_stop = min(t, t_end) - t_rel
    last = [a["h"] for a in apexes if a["t"] >= cfg.duration - PASS_WINDOW]
    in_band = bool(last) and len(last) >= 3 and all(APEX_BAND[0] <= h <= APEX_BAND[1] for h in last)
    if survived and not in_band:
        outcome = label_off_band(last)
    terr = [b["timing_err"] for b in bounces if b["timing_err"] is not None]
    summary = {
        "pass": bool(survived and in_band), "survived": survived, "failure": None if survived and in_band else outcome,
        "survival_s": max(0.0, t_stop), "bounces": len(bounces),
        "apex_last3s": {"n": len(last), "mean": float(np.mean(last)) if last else None,
                        "min": float(min(last)) if last else None, "max": float(max(last)) if last else None},
        "first_timing_err_ms": 1000 * terr[0] if terr else None,
        "timing_err_ms_last3s": [1000 * b["timing_err"] for b in bounces
                                 if b["t"] >= cfg.duration - PASS_WINDOW and b["timing_err"] is not None],
        "stroke": {"freq_hz": des.freq, "period_s": des.period, "amp_m": des.amp, "amp_cmd_m": vertical.amp_cmd,
                   "u_impact": des.u, "v_out": des.v_out, "v_in": des.v_in, "theta_rad": des.theta,
                   "peak_speed": des.peak_speed, "peak_acc": des.peak_acc} if rhythm else None,
        "envelope": env.summary(), "clamps": cp.clamps, "ik_worst_m": ik_worst,
        "grip": {"peak_moment_Nm": grip_peak,
                 "slip_tilt_end_deg": math.degrees(math.acos(min(1.0, (np.trace(R_slip) - 1) / 2)))}
        if gripped else None,
        "camera": {"frames": cam.n_frames, "hidden": cam.n_hidden, "missing": cam.n_missing},
        "t_release": t_rel, "commits": len(ctrl.commits),
        "flights_uncommitted": uncommitted_flights(bounces, [c["t"] - t_rel for c in ctrl.commits]),
        "commit_skips": {r: sum(k["reason"] == r for k in ctrl.skips) for r in SKIP_REASONS},
        "commits_tilt_clamped": sum(bool(c.get("tilt_clamped")) for c in ctrl.commits),
        "commit_frames_median": float(np.median([c["n_frames"] for c in ctrl.commits])) if ctrl.commits else None,
        "commit_lead_ms_median": float(1000 * np.median([c["t_hit"] - c["t"] for c in ctrl.commits]))
        if ctrl.commits else None,
    }
    log = {"bounces": bounces, "apexes": apexes, "commits": ctrl.commits, "skips": ctrl.skips}
    if shaper is not None:                 # only when on, so summaries of runs without it repeat exactly
        summary["shaper_active"] = shaper.active
    if mirror is not None:
        del summary["stroke"]
        summary["mirror"] = mirror_summary(mirror, bounces, t_rel)
        summary["contact"] = contact_motion(ticks, bounces, dt_c)
        log["mirror"] = mirror.log
    out = (summary, log)
    return out + (trace,) if record else out


def mirror_summary(mirror, bounces, t_rel):
    """The mirror's settings, and per bounce the alpha it had for that contact and the paddle's actual speed at
    impact over alpha times the ball's (1 = the paddle met the ball as the law intends). Each bounce is matched
    with the predicted contact nearest to it, within 50 ms."""
    ratios = []
    for b in bounces:
        t = b["t"] + t_rel
        near = min(mirror.log, key=lambda r: abs(r["t_hit"] - t), default=None)
        if near is None or abs(near["t_hit"] - t) > 0.05:
            b["alpha"] = None
            continue
        b["alpha"] = near["alpha"]
        b["t_hit_pred_err_ms"] = 1000 * (t - near["t_hit"])
        if near["alpha"] > 0 and b["v_in"][2] < 0:
            ratios.append(b["paddle_v"][2] / (near["alpha"] * -b["v_in"][2]))
    alphas = [b["alpha"] for b in bounces if b.get("alpha") is not None]
    return {"alpha0": mirror.alpha0, "energy_gain": mirror.cfg.energy_gain, "z_nom": mirror.cfg.z_nom,
            "look_ahead_s": mirror.look, "e_assumed": mirror.e, "z_start": mirror.z_start,
            "alpha_median": float(np.median(alphas)) if alphas else None,
            "impact_speed_ratio_median": float(np.median(ratios)) if ratios else None,
            "impact_speed_ratio": ratios}


CONTACT_WINDOW = 0.10      # s each side of a contact: the paddle's turn after it and the approach before it
ACC_SPAN = 5               # ticks each side for the accelerations below (20 ms in all: the dead-time jitter makes
                           # tick-to-tick differences spike)


def contact_motion(ticks, bounces, dt):
    """The paddle's turn at contacts: peak commanded and actual vertical acceleration within CONTACT_WINDOW of a
    contact and elsewhere, and the ticks on which the command path's clamps acted, near contacts and elsewhere."""
    if len(ticks) <= 2 * ACC_SPAN:
        return None
    t, z, vz, cl = (np.array(c) for c in zip(*ticks))
    k = ACC_SPAN
    a_cmd = np.zeros_like(z)
    a_act = np.zeros_like(z)
    a_cmd[k:-k] = (z[2 * k:] - 2 * z[k:-k] + z[:-2 * k]) / (k * dt) ** 2
    a_act[k:-k] = (vz[2 * k:] - vz[:-2 * k]) / (2 * k * dt)
    after_release = t >= 0
    near = np.zeros_like(after_release)
    for b in bounces:
        near |= np.abs(t - b["t"]) <= CONTACT_WINDOW
    clamped = np.diff(cl, prepend=cl[0]) > 0
    away = after_release & ~near

    def peak(a, sel):
        return float(np.abs(a[sel]).max()) if sel.any() else None
    return {"cmd_acc_peak_near": peak(a_cmd, near), "act_acc_peak_near": peak(a_act, near),
            "cmd_acc_peak_away": peak(a_cmd, away), "act_acc_peak_away": peak(a_act, away),
            "clamp_ticks_near": int((clamped & near).sum()), "clamp_ticks_away": int((clamped & away).sum())}


def uncommitted_flights(bounces, commit_times):
    """Flights that ended on the paddle with no commitment made during them. A flight runs from the release (or
    the previous impact) to the impact that ends it; times are from the release. Counted from the true impacts,
    so a flight the camera never saw still counts."""
    starts = [0.0] + [b["t"] for b in bounces[:-1]]
    return sum(not any(t0 <= tc < b["t"] for tc in commit_times) for t0, b in zip(starts, bounces))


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
    m, _ = model_for(physics)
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
