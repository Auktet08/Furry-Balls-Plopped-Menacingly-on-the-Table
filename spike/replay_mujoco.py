"""Replay a recorded take's ball track in MuJoCo, next to the UR5e (plan R9 data, R12-R15 sims).

    .venv/bin/mjpython spike/replay_mujoco.py runs/<track3d take>              # viewer (macOS needs mjpython)
    .venv/bin/mjpython spike/replay_mujoco.py runs/<take> --speed 0.25 --no-sim
    .venv/bin/python   spike/replay_mujoco.py runs/<take> --headless           # no window: checks and numbers

Viewer keys: SPACE pause/resume   R restart   UP / DOWN arrow speed x2 / /2

Scene: the Menagerie UR5e at sim_follow.py's start pose (flange up) with the flat placeholder paddle, standing still.
  orange   the recorded ball (track.csv, accepted points), moved kinematically (mocap), with a short trail
  white    (unless --no-sim) a simulated ball (gravity + quadratic air drag, --drag-cd, default 0.47), launched at every bounce's release (events.jsonl apex `release`:
           where free flight starts once the hand lets go, fitted in hindsight), then free flight under gravity
           (no drag, no contacts). It shows how ballistic the real ball is; it isn't a prediction.

Placement: the take is in the desk frame (Z up, origin at the iPad board centre). The desk-to-robot transform is a
lab measurement that doesn't exist yet, so by default the desk frame is only shifted (axes kept, --yaw 0) so that
the take's median impact point sits on the paddle face. --origin X Y Z puts the desk origin at that robot-frame
point instead (m), and --yaw turns the desk frame about Z (degrees).
"""

import argparse
import json
import os
import time

import mujoco
import mujoco.viewer  # launch_passive needs mjpython on macOS; --headless does not
import numpy as np

from sim_follow import ARM_JOINTS, BALL_MASS, BALL_R, FLANGE_QUAT, PADDLE_HALF_T, PADDLE_R, Q_START, SCENE

TRAIL = 15


def load(run, events="events.jsonl", launch="release"):
    d = np.genfromtxt(os.path.join(run, "track.csv"), delimiter=",", names=True)
    if "ok" in d.dtype.names:
        d = d[d["ok"] == 1]
    T, P = d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
    ev_path = os.path.join(run, events)
    evs = [json.loads(l) for l in open(ev_path)] if os.path.exists(ev_path) else []
    imps = [e for e in evs if e["type"] == "impact"]
    # sim launches: each apex's release state (where free flight starts once the hand lets go, fitted in hindsight);
    # takes from before `release` existed fall back to the impact's v_out
    rel = [{"t": e["release"]["t"], "p": e["release"]["p"], "v_out": e["release"]["v"],
            "period": None} for e in evs if e["type"] == "apex" and "release" in e]
    per = [e["period"] for e in imps if e.get("period")]
    launches = (rel if launch == "release" else []) or imps
    if launches and per:
        launches[0]["period"] = float(np.median(per))
    # (impact time, its low point): a flight ends at the low point of a later impact (the hand or racket has the
    # ball again); an impact's own low point can come after its contact when the contact was hidden
    lows = sorted((e["t"] - T[0], e["t_low"] - T[0]) for e in imps)
    return T - T[0], P, [dict(e, t=e["t"] - T[0]) for e in launches], lows


def build():
    spec = mujoco.MjSpec.from_file(str(SCENE))
    wrist = spec.body("wrist_3_link")
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, FLANGE_QUAT)
    axis = rot.reshape(3, 3)[:, 2]
    flange = np.array([0.0, 0.1, 0.0])
    wrist.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[PADDLE_R, PADDLE_HALF_T, 0],
                   pos=flange + axis * PADDLE_HALF_T, quat=FLANGE_QUAT, rgba=[0.8, 0.15, 0.15, 1], mass=0.15)
    wrist.add_site(name="paddle_face", pos=flange + axis * 2 * PADDLE_HALF_T, quat=FLANGE_QUAT)
    w = spec.worldbody
    real = w.add_body(name="real", mocap=True, pos=[0, 0, -1])
    real.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[BALL_R, 0, 0], rgba=[1, 0.55, 0.1, 0.9],
                  contype=0, conaffinity=0)
    for i in range(TRAIL):
        b = w.add_body(name=f"tr{i}", mocap=True, pos=[0, 0, -1])
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.004, 0, 0], rgba=[1, 0.55, 0.1, 0.6 * (1 - i / TRAIL)],
                   contype=0, conaffinity=0)
    sim = w.add_body(name="sim", pos=[0, 0, -1])
    sim.add_freejoint()
    sim.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[BALL_R, 0, 0], mass=BALL_MASS, rgba=[0.95, 0.95, 0.95, 1],
                 contype=0, conaffinity=0)
    m = spec.compile()
    m.opt.timestep = 0.001
    return m


class Replay:
    def __init__(self, m, d, T, P, imps, sim=True, lows=(), k_drag=0.0):
        self.m, self.d, self.T, self.P, self.imps, self.sim = m, d, T, P, imps, sim
        self.lows = np.array(lows).reshape(-1, 2)
        self.k_drag = k_drag
        self.body = m.body("sim").id
        self.real = m.body_mocapid[m.body("real").id]
        self.trail = [m.body_mocapid[m.body(f"tr{i}").id] for i in range(TRAIL)]
        j = m.body("sim").jntadr[0]
        self.qa, self.va = m.jnt_qposadr[j], m.jnt_dofadr[j]
        per = [e["period"] for e in imps if e.get("period")]
        self.hide_after = 1.5 * (np.median(per) if per else 0.4)
        self.restart()

    def restart(self):
        self.t, self.launched, self.hidden, self.sim_t = 0.0, None, True, 0.0
        self._hide_sim()

    def _hide_sim(self):
        self.d.qpos[self.qa:self.qa + 7] = [0, 0, -1, 1, 0, 0, 0]
        self.d.qvel[self.va:self.va + 6] = 0

    def advance(self, dt):
        """Move playback time on by dt seconds of take time; returns False at the end of the take.
        The sim keeps its own clock (sim_t) in whole timesteps and never runs ahead of playback time: stepping a
        full timestep for a partial one made the sim ball run ~8% fast at 120 Hz (fixed 2026-12-13)."""
        m, d = self.m, self.d
        self.t += dt
        due = [e for e in self.imps if e["t"] <= self.t]
        if self.sim and due and due[-1] is not self.launched:
            e = self.launched = due[-1]
            self.hidden = False
            d.qpos[self.qa:self.qa + 7] = [*e["p"], 1, 0, 0, 0]
            d.qvel[self.va:self.va + 6] = [*e["v_out"], 0, 0, 0]
            self.sim_t = e["t"]
        if not self.hidden:
            while self.sim_t + m.opt.timestep <= self.t:
                if self.k_drag:
                    v = d.qvel[self.va:self.va + 3]
                    d.xfrc_applied[self.body, :3] = -self.k_drag * np.linalg.norm(v) * v
                mujoco.mj_step(m, d)
                self.sim_t += m.opt.timestep
            nxt = self.lows[self.lows[:, 0] > self.launched["t"] + 0.02, 1]
            if self.t - self.launched["t"] > self.hide_after or (len(nxt) and self.t >= nxt[0]):
                self._hide_sim()
                self.hidden = True       # keep `launched`: the same release must not be launched again
        j = int(np.searchsorted(self.T, self.t, side="right"))
        if 0 < j < len(self.T) and self.T[j] - self.T[j - 1] < 0.03:      # between two close points: interpolate
            w = (self.t - self.T[j - 1]) / (self.T[j] - self.T[j - 1])
            d.mocap_pos[self.real] = self.P[j - 1] + w * (self.P[j] - self.P[j - 1])
        else:
            d.mocap_pos[self.real] = [0, 0, -1]                             # in a gap: hide
        for i, mc in enumerate(self.trail):
            jj = j - 1 - 2 * (i + 1)
            d.mocap_pos[mc] = self.P[jj] if jj >= 0 and self.t - self.T[jj] < 0.3 else [0, 0, -1]
        mujoco.mj_forward(m, d)
        return self.t < self.T[-1]

    def sim_minus_real(self):
        """(sim - real) in m, or None if either ball is hidden."""
        if self.launched is None or self.hidden or self.d.mocap_pos[self.real][2] < -0.5:
            return None
        return self.d.qpos[self.qa:self.qa + 3] - self.d.mocap_pos[self.real]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--no-sim", action="store_true", help="recorded ball only")
    ap.add_argument("--origin", type=float, nargs=3, help="robot-frame point (m) for the desk-frame origin")
    ap.add_argument("--yaw", type=float, default=0.0, help="desk frame turned about Z, degrees")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--events", default="events.jsonl", help="events file in the take folder")
    ap.add_argument("--drag-cd", type=float, default=0.47, help="sim ball drag coefficient (0 = no drag)")
    ap.add_argument("--launch", choices=("release", "impact"), default="release",
                    help="launch the sim ball at each release (default) or at each impact with its v_out")
    ap.add_argument("--loop", action="store_true", help="viewer: start over at the end")
    a = ap.parse_args()

    T, P, imps, lows = load(a.run.rstrip("/"), a.events, a.launch)
    m = build()
    d = mujoco.MjData(m)
    q = np.array([m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS])
    d.qpos[q] = Q_START
    if m.nu == len(ARM_JOINTS):
        d.ctrl[:] = Q_START          # Menagerie position actuators: hold the start pose
    m.opt.gravity[:] = [0, 0, -9.81]
    # The arm is shown, not simulated: freeze it (no gravity on its links, no actuators driving it).
    arm_dofs = np.array([m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS])
    m.dof_damping[arm_dofs] = 1e6
    mujoco.mj_forward(m, d)
    face = d.site("paddle_face").xpos.copy()

    c, s = np.cos(np.radians(a.yaw)), np.sin(np.radians(a.yaw))
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    if a.origin is not None:
        origin = np.array(a.origin)
    else:
        ref = np.median([e["p"] for e in imps], 0) - [0, 0, 0.03] if imps else np.median(P, 0) - [0, 0, 0.15]
        origin = face + [0, 0, BALL_R] - Rz @ ref
    P = P @ Rz.T + origin
    imps = [dict(e, p=(Rz @ np.array(e["p"]) + origin).tolist(), v_out=(Rz @ np.array(e["v_out"])).tolist())
            for e in imps]
    print(f"take {a.run}: {len(T)} points, {T[-1]:.1f} s, {len(imps)} impacts; desk origin at robot "
          f"{np.round(origin, 3).tolist()} m, yaw {a.yaw} deg (paddle face at {np.round(face, 3).tolist()})")
    rp = Replay(m, d, T, P, imps, sim=not a.no_sim, lows=lows, k_drag=0.5 * 1.2 * a.drag_cd * np.pi * BALL_R ** 2)

    if a.headless:
        errs, t_wall = [], time.perf_counter()
        while rp.advance(1 / 120):
            e = rp.sim_minus_real()
            if e is not None:
                errs.append((rp.t - rp.launched["t"], *e))
        E = np.array(errs).reshape(-1, 4)
        print(f"replayed in {time.perf_counter() - t_wall:.1f} s wall")
        for lo, hi in ((0, 0.05), (0.05, 0.1), (0.1, 0.2), (0.2, 0.3)):
            k = (E[:, 0] >= lo) & (E[:, 0] < hi)
            if k.any():
                print(f"  {lo*1000:3.0f}-{hi*1000:3.0f} ms after launch: sim - real height median "
                      f"{1000*np.median(E[k, 3]):+5.1f} mm, sideways {1000*np.median(np.hypot(E[k, 1], E[k, 2])):4.1f} mm")
        return

    state = {"pause": False, "speed": a.speed, "restart": False}

    def key(k):
        if k == 32:
            state["pause"] = not state["pause"]
        elif k == ord("R"):
            state["restart"] = True
        elif k == 265:
            state["speed"] *= 2
        elif k == 264:
            state["speed"] /= 2
        print(f"speed x{state['speed']:g}{'  paused' if state['pause'] else ''}")

    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        v.cam.lookat[:] = np.median(P, 0)
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.6, 135, -15
        last = time.perf_counter()
        while v.is_running():
            now = time.perf_counter()
            dt, last = now - last, now
            if state["restart"]:
                rp.restart()
                state["restart"] = False
            if not state["pause"]:
                with v.lock():
                    more = rp.advance(dt * state["speed"])
                if not more:
                    if a.loop:
                        rp.restart()
                    else:
                        state["pause"] = True
                        print("end of take (R to restart)")
            v.sync()
            time.sleep(max(0.0, 1 / 120 - (time.perf_counter() - now)))


if __name__ == "__main__":
    main()
