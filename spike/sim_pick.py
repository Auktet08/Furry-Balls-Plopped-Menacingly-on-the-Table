"""MuJoCo UR5e with a two-finger gripper that picks up a can at the position the cameras report.

    .venv/bin/mjpython spike/sim_pick.py                  # waits for can_detect.py; press p there to pick
    .venv/bin/mjpython spike/sim_pick.py --demo           # no cameras: a can at a fixed spot, picked every cycle
    .venv/bin/python   spike/sim_pick.py --demo --headless 20   # no window, prints each phase and the result

The chain it shows:

    can centre (camera frame) --camera pose--> can centre (robot frame) --> grasp waypoints
        --IK--> joint angles --rate limit--> actuators

The sim can is put wherever the cameras say the real can is, so the sim always grasps it: this proves the chain
from images to joint commands, not the accuracy of the position. Check that by measuring the real can's distance
with a tape and comparing it with the numbers can_detect.py prints.

The gripper is a generic sim-only parallel gripper; the project's real arm carries a paddle, not a gripper.

Scene:
    silver can          the simulated can, placed at the camera estimate (on a grey block if it floats)
    orange ghost        the newest raw camera estimate
    dark bar            where the camera bar stands, looking at the robot

Phases: home -> above the can -> down around it -> close -> lift -> hold. "reset" (r in can_detect.py) opens
the gripper, returns home and puts the can back.
"""

import argparse
import json
import math
import socket
import time
from pathlib import Path

import mujoco
import mujoco.viewer  # launch_passive needs mjpython on macOS; headless mode does not
import numpy as np

SCENE = Path(__file__).resolve().parent.parent / "third_party/mujoco_menagerie/universal_robots_ur5e/scene.xml"
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
              "wrist_3_joint"]
FLANGE_QUAT = np.array([-1.0, 1.0, 0.0, 0.0]) / math.sqrt(2)  # Menagerie attachment_site: z out of the flange
Q_SEED = np.array([-math.pi / 2, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0])  # tool roughly down

# Camera bar pose in the robot frame. The cameras look along -y (towards the robot). Set the height to the lens
# height above the surface the can stands on, so the can lands on the sim floor. pitch: downward tilt, degrees.
CAM_POS_DEFAULT = (0.0, 1.45, 0.30)

CAN_R, CAN_HALF, CAN_MASS = 0.033, 0.061, 0.05  # object: 330 ml can, empty (--obj-* flags change these)
HOME_TCP = np.array([0.0, 0.35, 0.40])
REACH = (0.25, 0.80)       # can radius from the base axis that the pick accepts, m
GRASP_BELOW_TOP = 0.035    # TCP (between the fingertips, 20 mm above their ends) this far below the can top
APPROACH_ABOVE = 0.12      # pre-grasp height above the can top
LIFT_ABOVE = 0.20          # lift until the TCP is this far above the original can top
V_TCP = 0.20               # m/s along each straight-line segment
QD_MAX = 1.5               # rad/s, joint speed limit on the commanded angles
FINGER_OPEN = 0.0      # finger slide, m; 0 = fully open
FINGER_X0 = 0.055      # finger centre from the gripper axis when open, m (set_object widens it for big objects)
FINGER_CLOSED = 0.045  # slide target when closed: 12 mm past contact, so the force limit sets the squeeze


def set_object(diameter, height, mass):
    """Size the object, and size the gripper so it opens 2 cm wider than the object on each side."""
    global CAN_R, CAN_HALF, CAN_MASS, FINGER_X0, FINGER_CLOSED
    CAN_R, CAN_HALF, CAN_MASS = diameter / 2, height / 2, mass
    FINGER_X0 = max(0.055, CAN_R + 0.006 + 0.020)
    if FINGER_X0 > 0.10:
        raise SystemExit(f"object {diameter * 100:.0f} cm wide is too wide for the sim gripper (max ~16 cm)")
    FINGER_CLOSED = (FINGER_X0 - 0.006) - CAN_R + 0.012
PEDESTAL_HALF = np.array([0.08, 0.08, 0.30])


def cam_rotation(pitch_deg):
    """Columns: where camera X (right), Y (down), Z (forward) point in the robot frame."""
    s, c = math.sin(math.radians(pitch_deg)), math.cos(math.radians(pitch_deg))
    return np.array([[-1.0, 0.0, 0.0], [0.0, s, -c], [0.0, -c, -s]]).T


def build_model(cam_pos, pitch_deg, obstacles=()):
    """obstacles: (name, centre xyz, half-size xyz) boxes, free bodies standing on the floor (path_check.py)."""
    spec = mujoco.MjSpec.from_file(str(SCENE))
    spec.option.timestep = 0.001
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10  # stiffer friction, so the grasp does not creep

    # Gripper on the flange. Its local z is the approach direction (out of the flange).
    g = spec.body("wrist_3_link").add_body(name="gripper", pos=[0, 0.1, 0], quat=FLANGE_QUAT)
    g.add_geom(name="palm", type=mujoco.mjtGeom.mjGEOM_BOX, size=[FINGER_X0 + 0.01, 0.02, 0.015], pos=[0, 0, 0.015],
               rgba=[0.25, 0.25, 0.28, 1], mass=0.3)
    for name, side in (("finger_l", 1.0), ("finger_r", -1.0)):
        fb = g.add_body(name=name, pos=[side * FINGER_X0, 0, 0.03])
        fb.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[-side, 0, 0], range=[0, FINGER_X0 - 0.005],
                     limited=mujoco.mjtLimited.mjLIMITED_TRUE, damping=5, armature=0.01)
        fb.add_geom(name=name + "_pad", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.006, 0.012, 0.045],
                    pos=[0, 0, 0.045], friction=[1.5, 0.01, 0.001], condim=4, mass=0.05, rgba=[0.15, 0.15, 0.15, 1])
        act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=600, kv=20)
        act.ctrlrange = [0, FINGER_X0 - 0.005]
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        act.forcerange = [-25, 25]  # about 25 N of squeeze per finger
        act.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
    g.add_site(name="tcp", pos=[0, 0, 0.10])
    # The Menagerie arm's position servos are plain springs, so it sags ~5 mm under gravity. The real UR5e
    # holds position to well under a millimetre, so compensate gravity on every arm and gripper body.
    obstacle_names = [o[0] for o in obstacles]
    for b in spec.bodies:
        if b.name not in ("world", "can", "ghost", "pedestal", *obstacle_names):
            b.gravcomp = 1.0

    world = spec.worldbody
    for name, centre, half in obstacles:
        ob = world.add_body(name=name, pos=list(centre))
        ob.add_freejoint()
        ob.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half), mass=0.4,
                    friction=[0.8, 0.01, 0.001], rgba=[0.85, 0.65, 0.25, 1])
    can = world.add_body(name="can", pos=[0, 0.45, CAN_HALF])
    can.add_freejoint()
    can.add_geom(name="can", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[CAN_R, CAN_HALF, 0], mass=CAN_MASS,
                 friction=[1.0, 0.01, 0.001], condim=4, rgba=[0.75, 0.78, 0.82, 1])
    ghost = world.add_body(name="ghost", mocap=True, pos=[0, 0.45, CAN_HALF])
    ghost.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[CAN_R * 1.1, CAN_HALF * 1.02, 0],
                   rgba=[1, 0.5, 0, 0.35], contype=0, conaffinity=0)
    ped = world.add_body(name="pedestal", mocap=True, pos=[0, 0, -2])  # a block under the can if it floats
    ped.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=PEDESTAL_HALF, rgba=[0.5, 0.5, 0.5, 1])

    cam = np.array(cam_pos)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, cam_rotation(pitch_deg).flatten())
    world.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.20, 0.015, 0.02], pos=cam, quat=quat,
                   rgba=[0.1, 0.1, 0.1, 1], contype=0, conaffinity=0)
    return spec.compile()


class Picker:
    """Waypoints in Cartesian space, IK every frame, rate-limited joint commands. Holds all state."""

    def __init__(self, m, d, cam_pos, pitch_deg):
        self.m, self.d = m, d
        self.ik_data = mujoco.MjData(m)
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ARM_JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.qlo, self.qhi = m.jnt_range[jids, 0], m.jnt_range[jids, 1]
        self.cam_pos, self.cam_r = np.array(cam_pos), cam_rotation(pitch_deg)
        can_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "can")
        j = m.body_jntadr[can_body]
        self.can_qa, self.can_va = m.jnt_qposadr[j], m.jnt_dofadr[j]
        self.ghost = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "ghost")]
        self.pedestal = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pedestal")]

        self.q_ik = Q_SEED.copy()
        err = self.ik(HOME_TCP, iters=300)
        if err > 0.005:
            raise RuntimeError(f"home pose IK did not converge ({err * 1000:.1f} mm)")
        self.q_home = self.q_ik.copy()
        self.q_cmd = self.q_home.copy()
        self.finger = FINGER_OPEN
        self.can_est = None        # newest camera estimate, robot frame
        self.can_placed = None     # where the sim can was last put
        self.phase = "idle"
        self.segments = []         # [(name, start, end)] straight lines for the TCP
        self.seg_t = 0.0
        self.wait_until = 0.0
        self.pick_top = None

    # ---- frames and placement ----
    def cam_to_world(self, p_cam):
        return self.cam_pos + self.cam_r @ np.asarray(p_cam, float)

    def place_can(self, p):
        """Put the sim can, at rest and upright, with its centre at p. A block goes under it if it floats."""
        p = np.array(p, float)
        p[2] = max(p[2], CAN_HALF)  # not below the floor
        d = self.d
        d.qpos[self.can_qa:self.can_qa + 7] = [*p, 1, 0, 0, 0]
        d.qvel[self.can_va:self.can_va + 6] = 0
        bottom = p[2] - CAN_HALF
        d.mocap_pos[self.pedestal] = [p[0], p[1], bottom - PEDESTAL_HALF[2]] if bottom > 0.01 else [0, 0, -2]
        self.can_placed = p

    def can_pos(self):
        return self.d.qpos[self.can_qa:self.can_qa + 3].copy()

    # ---- IK ----
    def ik(self, p_target, iters=10, damping=0.05):
        """Damped least squares: TCP to p_target, gripper pointing straight down. Spin about vertical is free."""
        d, m = self.ik_data, self.m
        q = self.q_ik.copy()
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jacSite(m, d, jacp, jacr, self.site)
            J = np.vstack([jacp[:, self.dadr], jacr[:, self.dadr]])
            z = d.site_xmat[self.site].reshape(3, 3)[:, 2]
            err = np.concatenate([p_target - d.site_xpos[self.site], np.cross(z, [0, 0, -1])])
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), err)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.qlo, self.qhi)
        self.q_ik = q
        return float(np.linalg.norm(err[:3]))

    def tcp(self):
        return self.d.site_xpos[self.site].copy()

    # ---- commands ----
    def start_pick(self):
        if self.phase != "idle":
            print(f"pick ignored: busy ({self.phase})")
            return
        if self.can_placed is None:
            print("pick ignored: no can position yet")
            return
        c = self.can_placed
        r = math.hypot(c[0], c[1])
        if not REACH[0] <= r <= REACH[1]:
            print(f"pick refused: can is {r:.2f} m from the base axis, outside {REACH} m")
            return
        top = c[2] + CAN_HALF
        above = np.array([c[0], c[1], top + APPROACH_ABOVE])
        grasp = np.array([c[0], c[1], top - GRASP_BELOW_TOP])
        self.pick_top = top
        self.segments = [("to above can", self.tcp(), above), ("down around can", above, grasp)]
        self.seg_t = 0.0
        self.phase = "moving"
        print(f"pick: can centre {np.round(c, 3)} m, {r:.2f} m from the base axis")

    def reset(self):
        self.finger = FINGER_OPEN
        self.segments = [("back home", self.tcp() + [0, 0, 0.0], HOME_TCP)]
        self.seg_t = 0.0
        self.phase = "resetting"

    # ---- per frame ----
    def step(self, now, dt):
        if self.phase in ("moving", "resetting", "lifting") and self.segments:
            name, a, b = self.segments[0]
            length = float(np.linalg.norm(b - a))
            self.seg_t += dt
            s = 1.0 if length < 1e-6 else min(1.0, self.seg_t * V_TCP / length)
            s_smooth = s * s * (3 - 2 * s)  # ease in and out
            self.ik(a + s_smooth * (b - a))
            if s >= 1.0 and np.linalg.norm(self.tcp() - b) < 0.004:
                print(f"  {name}: done ({np.linalg.norm(self.tcp() - b) * 1000:.1f} mm from target)")
                self.segments.pop(0)
                self.seg_t = 0.0
                if not self.segments:
                    if self.phase == "moving":
                        self.phase, self.finger, self.wait_until = "closing", FINGER_CLOSED, now + 0.8
                    elif self.phase == "lifting":
                        self.phase = "holding"
                        rise = self.can_pos()[2] - self.can_placed[2]
                        print(f"  holding: can raised {rise * 1000:.0f} mm -> "
                              f"{'PICKED' if rise > 0.1 else 'FAILED (can not in gripper)'}")
                    elif self.phase == "resetting":
                        self.phase = "idle"
                        if self.can_est is not None:
                            self.place_can(self.can_est)
                        print("  idle: ready for the next pick")
        elif self.phase == "closing" and now >= self.wait_until:
            t = self.tcp()
            self.segments = [("lift", t, np.array([t[0], t[1], self.pick_top + LIFT_ABOVE]))]
            self.seg_t = 0.0
            self.phase = "lifting"
            print("  closed: lifting")
        # Never jump: move the command towards the IK answer no faster than QD_MAX (ARM.md 12 rule 5).
        self.q_cmd += np.clip(self.q_ik - self.q_cmd, -QD_MAX * dt, QD_MAX * dt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--cam-pos", type=float, nargs=3, default=CAM_POS_DEFAULT,
                    help="camera bar position in the robot frame, m; z = lens height above the can's surface "
                         "(default %(default)s)")
    ap.add_argument("--cam-pitch", type=float, default=0.0, help="downward tilt of the cameras, degrees")
    ap.add_argument("--obj-diameter", type=float, default=2 * CAN_R, help="object diameter, m (default: can)")
    ap.add_argument("--obj-height", type=float, default=2 * CAN_HALF, help="object height, m (default: can)")
    ap.add_argument("--obj-mass", type=float, default=CAN_MASS, help="object mass, kg (default %(default)s)")
    ap.add_argument("--use-height", action="store_true",
                    help="use the cameras' height estimate (needs --cam-pos z measured). Default: the can stands "
                         "on the floor, so only its x, y come from the cameras and the lens height does not matter")
    ap.add_argument("--demo", action="store_true", help="no cameras: a can at a fixed spot, picked every cycle")
    ap.add_argument("--auto", action="store_true", help="pick by itself once the camera estimate is steady for 2 s")
    ap.add_argument("--headless", type=float, metavar="SECONDS", help="run without a window and print phases")
    args = ap.parse_args()
    set_object(args.obj_diameter, args.obj_height, args.obj_mass)
    print(f"object {args.obj_diameter * 100:.1f} cm wide, {args.obj_height * 100:.1f} cm tall, "
          f"{args.obj_mass * 1000:.0f} g; gripper opens to {(FINGER_X0 - 0.006) * 200:.1f} cm")

    m = build_model(args.cam_pos, args.cam_pitch)
    d = mujoco.MjData(m)
    p = Picker(m, d, args.cam_pos, args.cam_pitch)
    d.qpos[p.qadr] = p.q_home
    d.ctrl[:6] = p.q_home
    if args.demo:
        p.can_est = np.array([0.12, 0.50, CAN_HALF])
    p.place_can(p.can_est if p.can_est is not None else [0.6, -0.6, CAN_HALF])  # parked aside until seen
    mujoco.mj_forward(m, d)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    sock.setblocking(False)

    frame_dt = 1 / 60
    n_sub = max(1, round(frame_dt / m.opt.timestep))
    state = {"t_print": 0.0, "t_steady": None, "t_idle": 0.0, "last_phase": "idle"}

    def tick(now):
        while True:  # drain the socket
            try:
                msg = json.loads(sock.recv(4096))
            except BlockingIOError:
                break
            kind = msg.get("type")
            if kind == "can":
                est = p.cam_to_world(msg["p"])
                if not args.use_height:
                    est[2] = CAN_HALF  # standing on the floor; x, y do not depend on the lens height
                moved = p.can_est is None or np.linalg.norm(est - p.can_est) > 0.01
                state["t_steady"] = now if moved or state["t_steady"] is None else state["t_steady"]
                p.can_est = est
                d.mocap_pos[p.ghost] = est
                # Follow the camera while idle; ignore jitter under 1 cm so the can does not twitch.
                if p.phase == "idle" and (p.can_placed is None or np.linalg.norm(est - p.can_placed) > 0.01):
                    p.place_can(est)
            elif kind == "pick":
                p.start_pick()
            elif kind == "reset":
                p.reset()

        if p.phase == "idle":
            if p.phase != state["last_phase"]:
                state["t_idle"] = now
            if args.demo and now - state["t_idle"] > 1.0:
                p.start_pick()
            elif args.auto and state["t_steady"] is not None and now - state["t_steady"] > 2.0:
                p.start_pick()
        elif p.phase == "holding" and args.demo and now - p.wait_until > 3.0:
            p.reset()
        state["last_phase"] = p.phase

        p.step(now, frame_dt)
        d.ctrl[:6] = p.q_cmd
        d.ctrl[6:8] = p.finger
        for _ in range(n_sub):
            mujoco.mj_step(m, d)

        if now - state["t_print"] >= 2.0:
            state["t_print"] = now
            est = "none" if p.can_est is None else np.round(p.can_est, 3)
            print(f"t {now:5.1f}  phase {p.phase:9s}  can estimate {est}  sim can {np.round(p.can_pos(), 3)}")

    if args.headless:
        t0 = time.perf_counter()
        while (start := time.perf_counter()) - t0 < args.headless:
            tick(start - t0)
            time.sleep(max(0.0, frame_dt - (time.perf_counter() - start)))
        return

    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [0.0, 0.45, 0.2]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.8, -60, -25
        t0 = time.perf_counter()
        while v.is_running():
            start = time.perf_counter()
            with v.lock():
                tick(start - t0)
            v.sync()
            time.sleep(max(0.0, frame_dt - (time.perf_counter() - start)))


if __name__ == "__main__":
    main()
