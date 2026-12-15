"""Side-by-side video of a recorded take: both cameras (left) and a MuJoCo ball simulation (right).

    .venv/bin/python spike/render_take.py runs/<track3d take recorded with --video> [--speed 0.5] [--out x.mp4]

Left: camA over camB (the take's <cam>.avi), the detected ball circled, the latest bounce events written on top.
Right: MuJoCo, seen from camA's calibrated position (desk frame, Z up, grid = the desk plane z = 0).
  orange   the tracked ball (track.csv, accepted points) with a short trail
  white    a simulated ball (gravity + quadratic air drag, --drag-cd, default 0.47; 0 turns drag off), launched at every bounce's release (the apex event's `release`: where free flight
           starts once the hand lets go, fitted in hindsight) and then free under MuJoCo gravity (9.81, no drag,
           no spin). Hidden until the first release, from the next impact's low point until the next release
           (the hand has the ball), and when the next release is overdue (catch, or lost ball).
           It shows how ballistic the real ball is; it is not a prediction (the release is known only at the apex).
  The "sim - real" readout is the difference between the two balls now (height, sideways), and at each apex.

What to expect at the apex (~0.18 s after impact), worked out 2026-12-13 for take -181355:
  - Calibration: mostly cancels, because the sim is launched from the tracked impact (same calibration as the
    tracked ball), so a constant offset moves both. Only scale and shape errors show: baseline 0.3% off the tape
    (< 1 mm over a 15-20 cm arc), ~0.5 px reprojection (~0.5-2 mm per point). Total ~1-3 mm at most.
  - No drag in the sim: rising arcs measure ~10.3 m/s^2 against 9.81, so the sim should apex ~5-8 mm high.
  - Launch velocity from a short parabola fit: ~0.03-0.05 m/s error -> ~5-10 mm by the apex, either way.
  - Arcs warped by the tracker's frame alias (anipose-setup.md "Bounce events"): sim ~12 mm higher than on clean arcs.
  - Spin from the hand (Magnus): sideways, not modelled.
  Measured on -181355 (129 bounces, closed form): clean arcs +1 mm height / 10 mm sideways; warped arcs +13 / 8 mm.

Needs ffmpeg on PATH (H.264 mp4 out). Runs in .venv (MuJoCo), not .venv-calib.
"""

import argparse
import json
import os
import subprocess
import tomllib

import cv2
import mujoco
import numpy as np

BALL_R = 0.020
BALL_M = 0.0027
RHO_AIR = 1.2         # kg/m^3


def drag_k(cd):
    """Quadratic air drag, F = -k |v| v (N), for the 40 mm ball: k = 1/2 rho Cd A. Cd 0.47 = smooth sphere; with it
    the impact-launched sim's height error at the apex went from +5.7 to +2.1 mm median (2026-12-13, -184432)."""
    return 0.5 * RHO_AIR * cd * np.pi * BALL_R ** 2
TRAIL = 12            # tracked points in the trail
SIM_W, SIM_H = 800, 800

XML = f"""
<mujoco>
  <option timestep="0.0005" gravity="0 0 -9.81"/>
  <visual><global offwidth="{SIM_W}" offheight="{SIM_H}"/><quality shadowsize="2048"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1=".25 .26 .28" rgb2=".2 .21 .23" width="300" height="300"/>
    <material name="grid" texture="grid" texrepeat="10 10" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="0 0 2.5" dir="0 0 -1" diffuse=".8 .8 .8"/>
    <light pos="1 1 2" dir="-1 -1 -2" diffuse=".3 .3 .3"/>
    <geom type="plane" size="1 1 .01" material="grid" contype="0" conaffinity="0"/>
    <geom type="cylinder" fromto="0 0 0 0 0 .002" size=".005" rgba=".9 .9 .2 1" contype="0" conaffinity="0"/>
    <body name="sim" pos="0 0 -1"><freejoint/>
      <geom type="sphere" size="{BALL_R}" mass="{BALL_M}" rgba=".95 .95 .95 1" contype="0" conaffinity="0"/></body>
    <body name="real" mocap="true" pos="0 0 -1">
      <geom type="sphere" size="{BALL_R}" rgba="1 .55 .1 .85" contype="0" conaffinity="0"/></body>
    {''.join(f'<body name="tr{i}" mocap="true" pos="0 0 -1"><geom type="sphere" size="{0.004}" rgba="1 .55 .1 {0.6*(1-i/TRAIL):.2f}" contype="0" conaffinity="0"/></body>' for i in range(TRAIL))}
  </worldbody>
</mujoco>
"""


def cam_in_desk(session, k=0):
    """Camera k's centre and viewing direction in the desk frame (m), from calibration.toml + world_frame.npz."""
    with open(os.path.join(session, "calibration.toml"), "rb") as f:
        c = tomllib.load(f)[f"cam_{k}"]
    Rc = cv2.Rodrigues(np.array(c["rotation"], float))[0]
    tc = np.array(c["translation"], float)
    W = np.load(os.path.join(session, "world_frame.npz"))
    centre = W["R"] @ (-Rc.T @ tc / 1000.0) + W["t"]
    look = W["R"] @ (Rc.T @ np.array([0, 0, 1.0]))     # camera z axis = viewing direction
    return centre, look / np.linalg.norm(look)


def load_take(run, events="events.jsonl"):
    d = np.genfromtxt(os.path.join(run, "track.csv"), delimiter=",", names=True)
    d = d[d["ok"] == 1]
    T, P = d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
    evs = [json.loads(l) for l in open(os.path.join(run, events))]
    rep = json.load(open(os.path.join(run, "report.json")))
    vids = {}
    for name in ("camA", "camB"):
        vids[name] = (cv2.VideoCapture(os.path.join(run, f"{name}.avi")), np.load(os.path.join(run, f"{name}_t.npy")),
                      dict(np.load(os.path.join(run, f"{name}.npz"))))
    return T, P, evs, rep, vids


class VideoCursor:
    """Sequential reader: frame(t) -> the newest frame stamped <= t (and its stamp)."""

    def __init__(self, cap, ts):
        self.cap, self.ts, self.i, self.img = cap, ts, -1, None

    def frame(self, t):
        j = int(np.searchsorted(self.ts, t, side="right")) - 1
        while self.i < j:
            ok, img = self.cap.read()
            if not ok:
                break
            self.i, self.img = self.i + 1, img
        return self.img, (self.ts[self.i] if self.i >= 0 else None)


def text(img, s, xy, scale=0.5, color=(255, 255, 255), thick=1):
    for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):   # outline at the same thickness (thickness changes spacing)
        cv2.putText(img, s, (xy[0] + dx, xy[1] + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick, cv2.LINE_AA)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--speed", type=float, default=0.5, help="playback speed (0.5 = half speed)")
    ap.add_argument("--fps", type=float, default=60, help="output frame rate")
    ap.add_argument("--start", type=float, default=0.0, help="seconds into the take")
    ap.add_argument("--dur", type=float, help="seconds of the take to render (default: all)")
    ap.add_argument("--out", help="default <run>/side_by_side.mp4")
    ap.add_argument("--events", default="events.jsonl", help="events file in the take folder")
    ap.add_argument("--drag-cd", type=float, default=0.47, help="sim ball drag coefficient (0 = no drag)")
    ap.add_argument("--launch", choices=("release", "impact"), default="release",
                    help="launch the sim ball at each release (default) or, as first rendered on 2026-12-13, at each "
                         "impact with the impact event's v_out (shows the hand carrying the ball)")
    a = ap.parse_args()
    run = a.run.rstrip("/")
    T, P, evs, rep, vids = load_take(run, a.events)
    session = os.path.join(os.path.dirname(__file__), "..", rep["session"])
    scale = rep.get("video", {}).get("camA", {}).get("scale", 0.5)
    imps = [e for e in evs if e["type"] == "impact"]
    apxs = [e for e in evs if e["type"] == "apex"]
    # sim launches: each apex's release state (old takes without it: the impact's v_out)
    launches = [{"t": a_["release"]["t"], "p": a_["release"]["p"], "v_out": a_["release"]["v"]} for a_ in apxs
                if "release" in a_ and a.launch == "release"] or imps
    period = np.median([e["period"] for e in imps if e["period"]]) if imps else 0.4

    m = mujoco.MjModel.from_xml_string(XML)
    d = mujoco.MjData(m)
    rnd = mujoco.Renderer(m, SIM_H, SIM_W)
    sim_q = m.jnt_qposadr[m.body("sim").jntadr[0]]
    sim_v = m.jnt_dofadr[m.body("sim").jntadr[0]]
    real_mc = m.body_mocapid[m.body("real").id]
    sim_body = m.body("sim").id
    k_drag = drag_k(a.drag_cd)
    trail_mc = [m.body_mocapid[m.body(f"tr{i}").id] for i in range(TRAIL)]

    # free camera at camA's position, looking where camA looks (desk frame)
    cpos, look = cam_in_desk(session, 0)
    focus = np.array([*np.median(P[:, :2], 0), np.median(P[:, 2])])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = focus
    off = cpos - focus
    cam.distance = float(np.linalg.norm(off)) * 0.8
    cam.azimuth = float(np.degrees(np.arctan2(off[1], off[0])))
    cam.elevation = float(-np.degrees(np.arcsin(off[2] / np.linalg.norm(off))))

    cA = VideoCursor(*vids["camA"][:2])
    cB = VideoCursor(*vids["camB"][:2])
    detA, detB = vids["camA"][2], vids["camB"][2]
    t_lo = max(vids["camA"][1][0], vids["camB"][1][0]) + a.start
    t_hi = min(vids["camA"][1][-1], vids["camB"][1][-1])
    if a.dur:
        t_hi = min(t_hi, t_lo + a.dur)
    out = a.out or os.path.join(run, "side_by_side.mp4")
    W_out, H_out = 640 + SIM_W, 800
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
                           "-s", f"{W_out}x{H_out}", "-r", str(a.fps), "-i", "-", "-c:v", "libx264",
                           "-pix_fmt", "yuv420p", "-crf", "20", out], stdin=subprocess.PIPE)

    launched = None          # impact event the sim ball was launched from
    sim_t = None             # sim's current time (take clock)
    apex_err = {}            # apex index -> |sim - real| at the real apex time (m)
    n = int((t_hi - t_lo) / a.speed * a.fps)
    for k in range(n):
        t = t_lo + k * a.speed / a.fps
        # sim ball: launch at each impact whose time has passed, step to t
        due = [e for e in imps if e["t"] <= t]
        rel = [e for e in launches if e["t"] <= t]
        if rel and rel[-1] is not launched:
            launched = rel[-1]
            d.qpos[sim_q:sim_q + 3] = launched["p"]
            d.qpos[sim_q + 3:sim_q + 7] = [1, 0, 0, 0]
            d.qvel[sim_v:sim_v + 3] = launched["v_out"]
            d.qvel[sim_v + 3:sim_v + 6] = 0
            sim_t = launched["t"]
        # flight ends at the next impact's low point (the hand has the ball again), or 1.5 periods without one
        # (a later impact's low point: an impact's own low point can come after its contact when the contact was
        # hidden from the cameras, and must not end the flight it launched)
        nxt = [e["t_low"] for e in imps if launched is not None and e["t"] > launched["t"] + 0.02]
        visible = launched is not None and t - launched["t"] < 1.5 * period and (not nxt or t < nxt[0])
        if sim_t is not None:
            nstep = int(max(0.0, t - sim_t) / m.opt.timestep)
            for _ in range(nstep):
                if k_drag:
                    v = d.qvel[sim_v:sim_v + 3]
                    d.xfrc_applied[sim_body, :3] = -k_drag * np.linalg.norm(v) * v
                mujoco.mj_step(m, d)
            sim_t += nstep * m.opt.timestep
        if not visible:
            d.qpos[sim_q:sim_q + 3] = [0, 0, -1]
            d.qvel[sim_v:sim_v + 6] = 0
        # real ball: latest tracked point (if recent) and trail
        j = int(np.searchsorted(T, t, side="right"))
        real = None                      # interpolated between two close points (a stale point reads mm off at speed)
        if 0 < j < len(T) and T[j] - T[j - 1] < 0.03:
            real = P[j - 1] + (t - T[j - 1]) / (T[j] - T[j - 1]) * (P[j] - P[j - 1])
        d.mocap_pos[real_mc] = real if real is not None else [0, 0, -1]
        for i, mc in enumerate(trail_mc):
            jj = j - 1 - 2 * (i + 1)
            d.mocap_pos[mc] = P[jj] if jj >= 0 and t - T[jj] < 0.3 else [0, 0, -1]
        mujoco.mj_forward(m, d)
        rnd.update_scene(d, cam)
        sim_img = cv2.cvtColor(rnd.render(), cv2.COLOR_RGB2BGR)

        # apex error bookkeeping (sim launched from the impact before this apex)
        for ia, ap_ in enumerate(apxs):
            if ia not in apex_err and launched is not None and visible and ap_["t"] > launched["t"] and \
                    abs(t - ap_["t"]) <= a.speed / a.fps and real is not None:
                apex_err[ia] = d.qpos[sim_q:sim_q + 3] - real

        # camera panels
        panels = []
        for name, cur, det in (("camA", cA, detA), ("camB", cB, detB)):
            img, ts = cur.frame(t)
            img = np.zeros((400, 640, 3), np.uint8) if img is None else img.copy()
            if ts is not None:
                i = int(np.searchsorted(det["t"], ts))
                if i < len(det["t"]) and abs(det["t"][i] - ts) < 1e-6 and not np.isnan(det["u"][i]):
                    cv2.circle(img, (int(det["u"][i] * scale), int(det["v"][i] * scale)),
                               int(det["r"][i] * scale) + 4, (0, 140, 255), 2, cv2.LINE_AA)
            text(img, name, (10, 22), 0.6, (0, 255, 0))
            panels.append(img)
        left = np.vstack(panels)
        # event text
        last_imp = due[-1] if due else None
        last_apx = [e for e in apxs if e["t"] <= t]
        last_apx = last_apx[-1] if last_apx else None
        y = 50
        if last_imp is not None:
            flash = t - last_imp["t"] < 0.06
            per = "-" if last_imp["period"] is None else f"{last_imp['period']*1000:.0f} ms"
            dr = "-" if last_imp["dxy"] is None else "%+.0f, %+.0f mm" % tuple(1000 * np.array(last_imp["dxy"]))
            text(left, "IMPACT" if flash else "last impact", (10, y), 0.6, (0, 0, 255) if flash else (255, 255, 255), 2 if flash else 1)
            text(left, f"period {per}   drift {dr}", (10, y + 22))
            y += 44
        if last_apx is not None and (last_imp is None or last_apx["t"] > last_imp["t"]) and last_apx["h"] is not None:
            text(left, f"apex {last_apx['h']*1000:.0f} mm above impact", (10, y + 4), 0.55, (255, 255, 0))

        text(sim_img, "MuJoCo, from camA's position", (10, 24), 0.6, (200, 200, 200))
        text(sim_img, "ORANGE = real ball (cameras)", (10, 50), 0.6, (40, 150, 255), 2)
        text(sim_img, "WHITE = simulated ball (MuJoCo, gravity" + (f" + air drag, Cd {a.drag_cd:g})" if a.drag_cd else
                                                                  " only, no drag)"), (10, 76), 0.6, (255, 255, 255), 2)
        if launches is imps:
            text(sim_img, "white is launched at each impact with the impact's measured v_out", (10, 100), 0.45, (180, 180, 180))
            text(sim_img, "(fit on the first ~6 points after contact, gravity fixed)", (10, 120), 0.45, (180, 180, 180))
        else:
            text(sim_img, "white is launched at each release (hand lets go), fitted in hindsight from the real arc", (10, 100), 0.45, (180, 180, 180))
            text(sim_img, "expected: a few mm (calibration ~1-3 mm, mostly cancels)", (10, 120), 0.45, (180, 180, 180))
        if visible and real is not None:
            e = (d.qpos[sim_q:sim_q + 3] - real) * 1000
            text(sim_img, f"sim - real: height {e[2]:+5.1f} mm, sideways {np.hypot(*e[:2]):4.1f} mm"
                          f"   ({t - launched['t']:.2f} s after {'impact' if launches is imps else 'release'})", (10, SIM_H - 40), 0.55, (255, 255, 0))
        if apex_err:
            E_ = np.array(list(apex_err.values())) * 1000
            text(sim_img, f"at apex, median so far: height {np.median(E_[:, 2]):+.1f} mm, sideways "
                          f"{np.median(np.hypot(E_[:, 0], E_[:, 1])):.1f} mm  (n {len(E_)})", (10, SIM_H - 14), 0.5)
        text(sim_img, f"t {t - t_lo + a.start:6.2f} s   x{a.speed:g}", (SIM_W - 170, 24), 0.55)
        ff.stdin.write(np.hstack([left, sim_img]).tobytes())
    ff.stdin.close()
    ff.wait()
    print("wrote", out, f"({n} frames)")
    if apex_err:
        v = np.array(list(apex_err.values())) * 1000
        print(f"sim - real at apex (n {len(v)}): height median {np.median(v[:, 2]):+.1f} mm, "
              f"sideways median {np.median(np.hypot(v[:, 0], v[:, 1])):.1f} mm, "
              f"distance p90 {np.percentile(np.linalg.norm(v, axis=1), 90):.1f} mm")


if __name__ == "__main__":
    main()
