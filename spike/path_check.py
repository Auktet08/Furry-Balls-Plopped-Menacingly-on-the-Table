"""Check a pick path for collisions in MuJoCo before running it: accept it and pick the can, or reject it.

    .venv/bin/python   spike/path_check.py --scene clear --headless     # can only: accepted, picked
    .venv/bin/python   spike/path_check.py --scene nearby --headless    # boxes beside the can: still accepted
    .venv/bin/python   spike/path_check.py --scene blocked --headless   # a box in the way: rejected, arm stays home
    .venv/bin/python   spike/path_check.py --scene blocked --force --headless   # run it anyway: the collision
    .venv/bin/python   spike/path_check.py --compare                    # clear vs blocked, one image to send
    .venv/bin/mjpython spike/path_check.py --scene blocked              # live viewer, for your own screenshots
    .venv/bin/python   spike/path_check.py --listen                     # checks each scene scene_detect.py sends
                                                                        # and opens the 3D viewer on it (--no-viewer: images only)
    .venv/bin/python   spike/path_check.py --scene-file runs/<time>-scene/scene.json --headless

How it works (a side demo for the lab manager, not a plan gate; sim only, nothing moves the real arm):

    1. Plan   the same straight-line TCP waypoints as sim_pick.py: home -> above the can -> down around it -> lift,
              then a sideways move carrying the can MOVE_DIST along robot +y (parallel to the camera bar, away from
              the base: objects placed beside the can, as both cameras see them, are in its way). Sampled every
              1 cm, IK at every sample (warm-started), giving a joint path.
    2. Check  at every sample, put the arm in that pose and measure the distance from each arm and gripper
              collision geom to each obstacle with mj_geomDistance. Accept if the clearance stays >= 2 cm.
    3. Act    accepted: run the pick as sim_pick.py does. Rejected: stay home (or, with --force, run it anyway).

Headless runs save to runs/<time>-pathcheck-<scene>/: plan.png (path before moving: green = accepted, red =
rejected, big red dot = first collision, offending box red), final.png, contact.png (with --force) and
report.json. The object picked is a Red Bull can (it replaced the Classico jar on 2026-12-14). Its size is the one
scene_detect.py measured (scenes from version 4 on); presets and older scenes use RB_D x RB_H, the can as the cameras
measured it.
"""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np

import sim_pick as sp

ROOT = Path(__file__).resolve().parent.parent
JAR_D, JAR_H, JAR_MASS = 0.059, 0.17, 0.50  # the Red Bull can as both cameras measured it (04:52-04:57 sends:
                                             # widths 5.7-5.9 cm, height 17 cm; not yet checked with a ruler), full
RB_D, RB_H = JAR_D, JAR_H                    # (the Classico jar, used until 05:00, was 0.081 x 0.165 m, 0.45 kg)
JAR_XY = (-0.10, 0.40)     # robot frame, m: presets' can spot, near where the live can stands
SAMPLE_STEP = 0.01         # m between path samples
MOVE_DIR = np.array([0.0, 1.0, 0.0])  # after the lift, carry the can along robot +y: parallel to the camera bar
MOVE_DIST = 0.25           # m (--move-dist)
sp.LIFT_ABOVE = 0.115      # carry height: can bottom ~15 cm above the table. Shallow objects (up to ~13 cm with the
                           # 2 cm clearance) are passed over; taller ones in the way get the path rejected

# Boxes: (name, centre xyz, half-size xyz), robot frame, standing on the floor.
SCENES = {
    "clear": [],
    # nearby: beside the can's line of travel, 20 cm off it
    "nearby": [
        ("box1", (-0.30, 0.55, 0.10), (0.05, 0.05, 0.10)),
        ("box2", (0.10, 0.70, 0.08), (0.04, 0.04, 0.08)),
    ],
    "shallow": [  # a book in the way: the carried can passes over it with clearance
        ("box1", (-0.30, 0.55, 0.10), (0.05, 0.05, 0.10)),
        ("box2", (0.10, 0.70, 0.08), (0.04, 0.04, 0.08)),
        ("book", (-0.10, 0.57, 0.02), (0.10, 0.07, 0.02)),  # 20 x 14 x 4 cm, 6 cm beside the can
    ],
    "blocked": [
        ("box1", (-0.30, 0.55, 0.10), (0.05, 0.05, 0.10)),
        ("box2", (0.10, 0.70, 0.08), (0.04, 0.04, 0.08)),
        ("bottle", (-0.10, 0.57, 0.10), (0.04, 0.04, 0.10)),  # 8 x 8 x 20 cm, 9 cm beside the can
    ],
}

VIEW_LOOKAT, VIEW = [-0.05, 0.45, 0.12], (1.5, 180, -28)  # from the cameras' side (+x): the move runs left-right
GREEN, RED, ORANGE = [0.1, 0.85, 0.2, 1], [0.95, 0.1, 0.1, 1], [0.85, 0.65, 0.25, 1]


def body_name(m, b):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)


class PathCheck:
    def __init__(self, obstacles, clearance, jar_xy=JAR_XY, jar_size=(JAR_D, JAR_H)):
        self.jar_d, self.jar_h = jar_size
        sp.set_object(self.jar_d, self.jar_h, JAR_MASS)
        self.obstacles = obstacles
        self.clearance = clearance
        self.m = sp.build_model(sp.CAM_POS_DEFAULT, 0.0, obstacles)
        self.m.vis.global_.offwidth, self.m.vis.global_.offheight = 1280, 800
        self.d = mujoco.MjData(self.m)
        m, d = self.m, self.d
        self.p = sp.Picker(m, d, sp.CAM_POS_DEFAULT, 0.0)
        self.move_dist = MOVE_DIST
        self.jar = np.array([jar_xy[0], jar_xy[1], sp.CAN_HALF])
        self.p.can_est = self.jar.copy()
        self.p.place_can(self.jar)
        d.mocap_pos[self.p.ghost] = [0, 0, -2]  # sim_pick's camera-estimate marker: not used here
        mujoco.mj_forward(m, d)

        # Arm and gripper collision geoms: everything under the robot's base that can collide.
        robot_root = m.body_rootid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base")]
        self.arm_geoms = [g for g in range(m.ngeom)
                          if m.body_rootid[m.geom_bodyid[g]] == robot_root and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.obs_geoms = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, o[0]): o[0] for o in obstacles}
        self.jar_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "can")
        self.obs_start = {n: d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)].copy() for _, n in
                          self.obs_geoms.items()}

    # ---- 1. plan ----
    def plan(self):
        top = self.jar[2] + sp.CAN_HALF
        home = self.p.tcp()
        above = np.array([*self.jar[:2], top + sp.APPROACH_ABOVE])
        grasp = np.array([*self.jar[:2], top - sp.GRASP_BELOW_TOP])
        lift = np.array([*self.jar[:2], top + sp.LIFT_ABOVE])
        self.move_name = f"{self.move_dist * 100:.0f} cm sideways move"
        self.move_end = lift + MOVE_DIR * self.move_dist
        segs = [("home -> above can", home, above), ("down around can", above, grasp), ("lift", grasp, lift),
                (self.move_name, lift, self.move_end)]
        samples = []  # (segment name, fraction along it, tcp target, joint angles)
        self.carry = []  # per sample: is the can in the gripper?
        self.p.q_ik = self.p.q_home.copy()
        for name, a, b in segs:
            n = max(1, math.ceil(np.linalg.norm(b - a) / SAMPLE_STEP))
            for i in range(n + 1):
                f = i / n
                tgt = a + f * (b - a)
                self.p.ik(tgt, iters=30)
                samples.append((name, f, tgt, self.p.q_ik.copy()))
                self.carry.append(name == self.move_name or (name == "lift" and f > 0))
        self.p.q_ik = self.p.q_home.copy()
        self.samples = samples
        return samples

    def jar_in_gripper(self, tcp):
        """Where the carried can's centre is for a TCP position (it hangs straight down from the grasp)."""
        return np.asarray(tcp) - [0, 0, sp.CAN_HALF - sp.GRASP_BELOW_TOP]

    # ---- 2. check ----
    def check(self):
        m = self.m
        r, r_end = math.hypot(*self.jar[:2]), math.hypot(*self.move_end[:2])
        self.reachable = all(sp.REACH[0] <= x <= sp.REACH[1] for x in (r, r_end))
        if not self.reachable:
            self.first_hit, self.min_clearance, self.accepted = None, None, False
            self.verdict = (f"PATH REJECTED: out of reach (can {r:.2f} m, end of the move {r_end:.2f} m from the base "
                            f"axis; needs {sp.REACH[0]}-{sp.REACH[1]} m)")
            print(self.verdict)
            return False
        dd = mujoco.MjData(m)
        dd.qpos[:] = self.d.qpos
        fromto = np.zeros(6)
        best = math.inf
        first_hit = first_touch = None  # first sample inside the clearance; first sample actually touching
        for k, (seg, f, tgt, q) in enumerate(self.samples):
            dd.qpos[self.p.qadr] = q
            if self.carry[k]:
                dd.qpos[self.p.can_qa:self.p.can_qa + 7] = [*self.jar_in_gripper(tgt), 1, 0, 0, 0]
            mujoco.mj_kinematics(m, dd)
            movers = self.arm_geoms + ([self.jar_geom] if self.carry[k] else [])
            for og, oname in self.obs_geoms.items():
                for ag in movers:
                    dist = mujoco.mj_geomDistance(m, dd, ag, og, 0.5, fromto)
                    best = min(best, dist)
                    hit = {"sample": k, "segment": seg, "fraction": f, "obstacle": oname,
                           "link": "the carried can" if ag == self.jar_geom else body_name(m, m.geom_bodyid[ag]),
                           "distance_m": float(dist),
                           "point": ((fromto[:3] + fromto[3:]) / 2).tolist(), "tcp": tgt.tolist()}
                    if dist < self.clearance and first_hit is None:
                        first_hit = hit
                    if dist <= 0 and first_touch is None:
                        first_touch = hit
        self.first_hit = first_touch or first_hit
        self.min_clearance = None if not self.obs_geoms else float(best)
        self.accepted = first_hit is None
        if self.accepted:
            c = "no obstacles" if self.min_clearance is None else f"min clearance {self.min_clearance * 100:.1f} cm"
            self.verdict = f"PATH ACCEPTED: {c}"
        else:
            h = self.first_hit
            what = "would hit" if first_touch else f"comes within {h['distance_m'] * 100:.1f} cm of"
            self.verdict = f"PATH REJECTED: {h['link']} {what} {h['obstacle']} at {h['fraction']:.0%} of '{h['segment']}'"
            self.m.geom_rgba[[g for g, n in self.obs_geoms.items() if n == h["obstacle"]][0]] = RED
        print(self.verdict)
        return self.accepted

    # ---- drawing ----
    def add_markers(self, scn, contacts=()):
        def sphere(pos, r, rgba):
            if scn.ngeom >= scn.maxgeom:
                return
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, [r, 0, 0],
                                np.asarray(pos, float), np.eye(3).flatten(), np.asarray(rgba, np.float32))
            scn.ngeom += 1
        colour = GREEN if self.accepted else RED
        for k, (_, _, tgt, _) in enumerate(self.samples):
            if k % 2 == 0:
                sphere(tgt, 0.007, colour)
        if self.first_hit:
            sphere(self.first_hit["point"], 0.025, RED)
        for c in contacts:
            sphere(c, 0.015, [1, 0, 1, 1])

    # ---- 3. act ----
    def run(self, execute, renderer=None, out=None, max_t=20.0, on_frame=None):
        """Play the pick (if execute) and log arm-obstacle contacts. Returns a dict of results."""
        m, d, p = self.m, self.d, self.p
        frame_dt = 1 / 60
        n_sub = max(1, round(frame_dt / m.opt.timestep))
        contacts, first_contact = [], None
        obs_set = set(self.obs_geoms)
        arm_set = set(self.arm_geoms)
        if execute:
            p.start_pick()
        t = 0.0
        while t < max_t:
            if p.phase == "holding":  # lifted: carry the can sideways along the planned line
                p.phase, move_t, a = "carrying", 0.0, p.tcp()
                b = a + MOVE_DIR * self.move_dist
                print(f"  carrying the can {self.move_dist * 100:.0f} cm sideways")
            if p.phase == "carrying":
                move_t += frame_dt
                s = min(1.0, move_t * sp.V_TCP / self.move_dist)
                p.ik(a + s * s * (3 - 2 * s) * (b - a))
                if s >= 1.0 and np.linalg.norm(p.tcp() - b) < 0.004:
                    p.phase = "done"
            carrying = p.phase in ("lifting", "holding", "carrying", "done")
            movers = arm_set | ({self.jar_geom} if carrying else set())
            p.step(t, frame_dt)
            d.ctrl[:6] = p.q_cmd
            d.ctrl[6:8] = p.finger
            for _ in range(n_sub):
                mujoco.mj_step(m, d)
                for i in range(d.ncon):
                    c = d.contact[i]
                    pair = {c.geom1, c.geom2}
                    if pair & obs_set and pair & movers:
                        og = (pair & obs_set).pop()
                        ag = (pair & movers).pop()
                        if first_contact is None:
                            who = "the carried can" if ag == self.jar_geom else body_name(m, m.geom_bodyid[ag])
                            first_contact = {"t": round(d.time, 3), "obstacle": self.obs_geoms[og],
                                             "link": who, "pos": c.pos.tolist()}
                            print(f"  CONTACT at t {d.time:.2f} s: {first_contact['link']} hit {first_contact['obstacle']}")
                            if renderer is not None:
                                self.snapshot(renderer, out / "contact.png",
                                              f"RAN ANYWAY: {first_contact['link']} hit {first_contact['obstacle']}",
                                              contacts=[c.pos.copy()])
                        if len(contacts) < 200:
                            contacts.append(c.pos.copy())
            t += frame_dt
            if on_frame:
                if on_frame(t) is False:
                    break
            if p.phase == "done" or (not execute and t > 1.0):
                break
        rise = float(p.can_pos()[2] - self.jar[2])  # still in the gripper after the move?
        moved = {n: float(np.linalg.norm(d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)] - s0))
                 for n, s0 in self.obs_start.items()}
        res = {"executed": execute, "phase": p.phase, "jar_rise_m": rise, "picked": rise > 0.05,
               "first_contact": first_contact, "n_contact_points": len(contacts), "obstacle_moved_m": moved}
        if execute:
            print(f"  can raised {rise * 1000:.0f} mm -> {'PICKED and still held' if rise > 0.05 else 'NOT HELD'}")
            for n, dist in moved.items():
                if dist > 0.005:
                    print(f"  {n} pushed {dist * 100:.1f} cm")
        self.contacts = contacts
        return res

    # ---- images ----
    def snapshot(self, renderer, path, banner, contacts=()):
        cam = mujoco.MjvCamera()
        cam.lookat[:] = VIEW_LOOKAT
        cam.distance, cam.azimuth, cam.elevation = VIEW
        renderer.update_scene(self.d, camera=cam)
        self.add_markers(renderer.scene, contacts)
        img = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
        colour = (40, 170, 40) if banner.startswith("PATH ACCEPTED") else (40, 40, 210)
        cv2.rectangle(img, (0, 0), (img.shape[1], 56), (25, 25, 25), -1)
        cv2.putText(img, banner, (18, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.85, colour, 2, cv2.LINE_AA)
        cv2.imwrite(str(path), img)
        return img


def obstacles_from_args(args):
    obs = list(SCENES[args.scene]) if args.scene else []
    for i, (x, y, sx, sy, h) in enumerate(args.obstacle or []):
        obs.append((f"user{i + 1}", (x, y, h / 2), (sx / 2, sy / 2, h / 2)))
    return obs


def load_scene_file(path):
    """scene.json from scene_detect.py -> (can xy, obstacles, can (diameter, height)), robot frame. The can's size is
    the detected one when the scene has it (scene_detect version 4: the larger of the two camera widths, and the
    height); older scenes get RB_D x RB_H."""
    sc = json.loads(Path(path).read_text()) if not isinstance(path, dict) else path
    obs = [(o["name"], tuple(o["centre"]), tuple(o["half_size"])) for o in sc["obstacles"]]
    j = sc["jar"]
    size = (max(j["widths_m"]), j["height_m"]) if "widths_m" in j and "height_m" in j else (JAR_D, JAR_H)
    return tuple(j["xy"]), obs, size


def run_headless(label, obstacles, clearance, force, out_root, jar_xy=JAR_XY, jar_size=(JAR_D, JAR_H)):
    out = out_root / label if out_root else ROOT / "runs" / f"{time.strftime('%Y%m%d-%H%M%S')}-pathcheck-{label}"
    base, k = out, 1
    while out.exists():  # never overwrite an earlier run
        k += 1
        out = base.with_name(f"{base.name}-{k}")
    out.mkdir(parents=True)
    pc = PathCheck(obstacles, clearance, jar_xy, jar_size)
    pc.plan()
    pc.check()
    renderer = mujoco.Renderer(pc.m, height=800, width=1280)
    plan_img = pc.snapshot(renderer, out / "plan.png", pc.verdict)
    execute = pc.reachable and (pc.accepted or force)
    if not execute:
        print("  arm stays home")
    res = pc.run(execute, renderer, out)
    if not execute:
        final = "Rejected: arm held at home"
    elif pc.accepted:
        final = f"PATH ACCEPTED: {'can picked and carried ' + f'{pc.move_dist * 100:.0f} cm sideways' if res['picked'] else 'can NOT held'}"
    else:
        fc = res["first_contact"]
        final = f"RAN ANYWAY: {fc['link']} hit {fc['obstacle']}" if fc else "RAN ANYWAY: no contact"
    pc.snapshot(renderer, out / "final.png", final, contacts=pc.contacts[::10])
    renderer.close()
    report = {"label": label, "verdict": pc.verdict, "accepted": pc.accepted, "clearance_required_m": clearance,
              "min_clearance_m": pc.min_clearance, "first_collision": pc.first_hit, "forced": force and not pc.accepted,
              "jar": {"centre": pc.jar.tolist(), "diameter_m": pc.jar_d, "height_m": pc.jar_h},
              "obstacles": [{"name": n, "centre": list(c), "half_size": list(h)} for n, c, h in obstacles],
              "n_path_samples": len(pc.samples), **res}
    (out / "report.json").write_text(json.dumps(report, indent=2))
    print(f"  saved {out}")
    return out, plan_img


def listen(port, clearance, force, viewer=True):
    """Wait for scene messages from scene_detect.py; check each one and show plan.png | final.png.

    With viewer, each scene also opens the live 3D MuJoCo viewer (a separate mjpython process, because the model is
    rebuilt for every scene); the previous scene's viewer is closed first."""
    import socket
    import subprocess
    import sys
    # mjpython exists only on macOS (the viewer needs the main thread there); elsewhere plain python runs it.
    mjpython = Path(sys.executable).with_name("mjpython") if sys.platform == "darwin" else Path(sys.executable)
    proc = subprocess.Popen([str(mjpython), str(Path(__file__).resolve()), "--idle-viewer"]) if viewer else None
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.setblocking(False)
    win = "path_check --listen (q quits)"
    view = np.zeros((500, 1600, 3), np.uint8)
    cv2.putText(view, f"waiting for a scene from scene_detect.py (port {port})", (30, 250),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (200, 200, 200), 2)
    print(f"listening on 127.0.0.1:{port}")
    while True:
        cv2.imshow(win, view)
        if cv2.waitKey(50) & 0xFF == ord("q"):
            break
        try:
            msg = json.loads(sock.recv(65536))
        except BlockingIOError:
            continue
        if msg.get("type") != "scene":
            continue
        jar_xy, obstacles, jar_size = load_scene_file(msg)
        print(f"== scene: can at {np.round(jar_xy, 3)} (robot frame), {jar_size[0] * 100:.1f} x {jar_size[1] * 100:.1f} cm, "
              f"{len(obstacles)} obstacle(s)")
        out, _ = run_headless("live" + ("-force" if force else ""), obstacles, clearance, force, None, jar_xy, jar_size)
        (out / "scene.json").write_text(json.dumps(msg, indent=2))
        imgs = [cv2.imread(str(out / n)) for n in ("plan.png", "final.png")]
        view = cv2.hconcat([cv2.resize(i, (800, 500), interpolation=cv2.INTER_AREA) for i in imgs])
        if viewer:
            if proc is not None and proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=5)
            cmd = [str(mjpython), str(Path(__file__).resolve()), "--scene-file", str(out / "scene.json"),
                   "--clearance", str(clearance), "--move-dist", str(MOVE_DIST)] + (["--force"] if force else [])
            proc = subprocess.Popen(cmd)
    if proc is not None and proc.poll() is None:
        proc.terminate()
    cv2.destroyAllWindows()


def run_idle_viewer():
    """The 3D sim with the robot at home and no can, shown by --listen until the first scene arrives."""
    import mujoco.viewer
    pc = PathCheck([], 0.02)
    pc.p.place_can([0.6, -0.6, sp.CAN_HALF])  # can parked out of view until a scene arrives
    mujoco.mj_forward(pc.m, pc.d)
    with mujoco.viewer.launch_passive(pc.m, pc.d) as v:
        v.cam.lookat[:] = VIEW_LOOKAT
        v.cam.distance, v.cam.azimuth, v.cam.elevation = VIEW
        if hasattr(v, "set_texts"):
            v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, "waiting for a scene from scene_detect.py", ""))
        while v.is_running():
            v.sync()
            time.sleep(1 / 30)


def run_viewer(obstacles, clearance, force, jar_xy=JAR_XY, jar_size=(JAR_D, JAR_H)):
    import mujoco.viewer
    pc = PathCheck(obstacles, clearance, jar_xy, jar_size)
    pc.plan()
    pc.check()
    execute = pc.reachable and (pc.accepted or force)
    with mujoco.viewer.launch_passive(pc.m, pc.d) as v:
        v.cam.lookat[:] = VIEW_LOOKAT
        v.cam.distance, v.cam.azimuth, v.cam.elevation = VIEW
        if hasattr(v, "set_texts"):
            v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, pc.verdict, ""))
        t_start = time.perf_counter() + 2.0  # show the planned path for 2 s first

        def draw():
            with v.lock():
                v.user_scn.ngeom = 0
                pc.add_markers(v.user_scn, getattr(pc, "contacts", [])[::10])
            v.sync()

        pc.contacts = []
        while v.is_running() and time.perf_counter() < t_start:
            draw()
            time.sleep(1 / 30)
        if not execute:
            print("  arm stays home (close the window to quit)")

        def on_frame(t):
            draw()
            time.sleep(1 / 60)
            return v.is_running()

        pc.run(execute, max_t=20.0, on_frame=on_frame)
        while v.is_running():
            draw()
            time.sleep(1 / 30)


def main():
    global MOVE_DIST
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", choices=list(SCENES), help="preset obstacle layout")
    ap.add_argument("--obstacle", type=float, nargs=5, action="append", metavar=("X", "Y", "SX", "SY", "H"),
                    help="add a box: centre x y, size sx sy, height h (robot frame, m); repeatable")
    ap.add_argument("--clearance", type=float, default=0.02, help="minimum arm-obstacle distance, m (%(default)s)")
    ap.add_argument("--force", action="store_true", help="run a rejected path anyway, to show the collision")
    ap.add_argument("--headless", action="store_true", help="no window: save images and report.json")
    ap.add_argument("--compare", action="store_true", help="headless clear vs blocked, side by side in compare.png")
    ap.add_argument("--scene-file", help="scene.json from scene_detect.py (can and obstacles, robot frame)")
    ap.add_argument("--listen", action="store_true", help="check every scene scene_detect.py sends")
    ap.add_argument("--port", type=int, default=5007)
    ap.add_argument("--no-viewer", action="store_true", help="with --listen: images only, no 3D viewer per scene")
    ap.add_argument("--move-dist", type=float, default=MOVE_DIST,
                    help="how far the lifted can is carried sideways (robot +y), m (%(default)s)")
    ap.add_argument("--idle-viewer", action="store_true", help=argparse.SUPPRESS)  # used by --listen
    args = ap.parse_args()
    MOVE_DIST = args.move_dist

    if args.idle_viewer:
        run_idle_viewer()
        return
    if args.listen:
        listen(args.port, args.clearance, args.force, viewer=not args.no_viewer)
        return
    if args.scene_file:
        jar_xy, obstacles, jar_size = load_scene_file(args.scene_file)
        if args.headless:
            run_headless("file" + ("-force" if args.force else ""), obstacles, args.clearance, args.force, None, jar_xy,
                         jar_size)
        else:
            run_viewer(obstacles, args.clearance, args.force, jar_xy, jar_size)
        return

    if args.compare:
        root = ROOT / "runs" / f"{time.strftime('%Y%m%d-%H%M%S')}-pathcheck-compare"
        imgs = []
        for label in ("clear", "blocked"):
            print(f"== {label}")
            _, img = run_headless(label, SCENES[label], args.clearance, False, root)
            imgs.append(img)
        both = cv2.hconcat([cv2.resize(i, (960, 600), interpolation=cv2.INTER_AREA) for i in imgs])
        cv2.imwrite(str(root / "compare.png"), both)
        print(f"saved {root / 'compare.png'}")
        return
    if args.scene is None and not args.obstacle:
        args.scene = "clear"
    label = args.scene or "custom"
    obstacles = obstacles_from_args(args)
    if args.headless:
        run_headless(label + ("-force" if args.force else ""), obstacles, args.clearance, args.force, None)
    else:
        run_viewer(obstacles, args.clearance, args.force)


if __name__ == "__main__":
    main()
