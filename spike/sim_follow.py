"""MuJoCo UR5e with a paddle that follows the real ball, fed by stereo.py over UDP.

    .venv/bin/mjpython spike/sim_follow.py           # macOS needs mjpython for the MuJoCo viewer
    .venv/bin/mjpython spike/sim_follow.py --demo    # no cameras: a fake ball moves in a slow figure-8
    .venv/bin/python   spike/sim_follow.py --demo --headless 10   # no window, prints tracking numbers

What it shows: the chain from a camera measurement to joint commands.

    ball (camera frame) --camera pose--> ball (robot frame) --smooth, clamp--> paddle target
        --IK--> joint angles --rate limit--> actuators

On the real arm only the last arrow changes: the rate-limited joint angles go to servoJ at 500 Hz over RTDE
(ARM.md 7.2). This sim has no servoJ lag, no speed scaling and no safety stops; the plan's step 5 adds the lag.

Scene:
    orange ghost ball   where the cameras say the real ball is (no physics)
    white ball          a simulated ball. Press d in the stereo window (or pass --drop-every) to drop it from
                        the ghost ball's position onto the paddle
    dark bar            where the camera bar would stand, looking at the robot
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
Q_START = np.array([-math.pi / 2, -math.pi / 2, math.pi / 2, math.pi / 2, -math.pi / 2, 0.0])  # flange up
FLANGE_QUAT = np.array([-1.0, 1.0, 0.0, 0.0]) / math.sqrt(2)  # Menagerie attachment_site: z out of the flange

# Where the camera bar stands in the robot's frame, and how it is turned. The cameras look along -y (towards
# the robot), level. Columns: where camera X (right), Y (down), Z (forward) point in the robot frame.
CAM_R = np.array([[-1.0, 0.0, 0.0],
                  [0.0, 0.0, -1.0],
                  [0.0, -1.0, 0.0]]).T
CAM_POS_DEFAULT = (0.0, 1.45, 0.55)  # a ball 1 m in front of the bar, centred, lands at (0, 0.45, 0.55)

PADDLE_R, PADDLE_HALF_T = 0.075, 0.004
BALL_R, BALL_MASS = 0.020, 0.0027
BELOW_BALL = 0.10        # paddle face this far under the ball, m
REACH = (0.30, 0.75)     # paddle target radius from the base axis, m: clear of the base, short of full reach
Z_RANGE = (0.15, 0.80)
SMOOTH_TAU = 0.08        # s, low-pass on the ball position before it becomes a target
QD_MAX = 2.0             # rad/s, joint speed limit on the commanded angles


def build_model(cam_pos, timestep=0.001):
    spec = mujoco.MjSpec.from_file(str(SCENE))
    spec.option.timestep = timestep
    wrist = spec.body("wrist_3_link")
    # Flat paddle on the flange. The real one is slightly concave and needs an adapter (plan R10).
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, FLANGE_QUAT)
    axis = rot.reshape(3, 3)[:, 2]
    flange = np.array([0.0, 0.1, 0.0])
    wrist.add_geom(name="paddle", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[PADDLE_R, PADDLE_HALF_T, 0],
                   pos=flange + axis * PADDLE_HALF_T, quat=FLANGE_QUAT, rgba=[0.8, 0.15, 0.15, 1], mass=0.15)
    wrist.add_site(name="paddle_face", pos=flange + axis * 2 * PADDLE_HALF_T, quat=FLANGE_QUAT)

    world = spec.worldbody
    ghost = world.add_body(name="ghost", mocap=True, pos=[0, 0.45, 0.55])
    ghost.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[BALL_R * 1.2, 0, 0], rgba=[1, 0.5, 0, 0.6],
                   contype=0, conaffinity=0)
    ball = world.add_body(name="ball", pos=[0.6, 0.9, BALL_R])
    ball.add_freejoint()
    # solref (-stiffness, -damping) sets the bounce: ~0.85 restitution here, a placeholder until plan R11.
    ball.add_geom(name="ball", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[BALL_R, 0, 0], mass=BALL_MASS,
                  rgba=[1, 1, 1, 1], solref=[-1.0e5, -32.0], priority=1)
    cam = np.array(cam_pos)
    world.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.20, 0.02, 0.015], pos=cam, rgba=[0.1, 0.1, 0.1, 1],
                   contype=0, conaffinity=0)
    for dx in (-0.075, 0.075):
        world.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.012, 0.01, 0], pos=cam + [dx, -0.025, 0],
                       quat=[1, 1, 0, 0], rgba=[0.3, 0.3, 0.35, 1], contype=0, conaffinity=0)
    return spec.compile()


class Follower:
    """Turns ball positions (camera frame) into joint commands. Holds all state between frames."""

    def __init__(self, m, cam_pos):
        self.m = m
        self.ik_data = mujoco.MjData(m)
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "paddle_face")
        jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ARM_JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.qlo, self.qhi = m.jnt_range[jids, 0], m.jnt_range[jids, 1]
        self.cam_pos = np.array(cam_pos)
        self.ball_raw = None      # newest ball position, robot frame
        self.ball_smooth = None
        self.t_ball = -1.0
        self.q_ik = Q_START.copy()
        self.q_cmd = Q_START.copy()
        self.target = None

    def cam_to_world(self, p_cam):
        return self.cam_pos + CAM_R @ np.asarray(p_cam)

    def on_ball(self, p_cam, now):
        self.ball_raw = self.cam_to_world(p_cam)
        self.t_ball = now

    def fresh(self, now):
        return self.ball_raw is not None and now - self.t_ball < 0.5

    def paddle_target(self, dt):
        a = 1.0 - math.exp(-dt / SMOOTH_TAU)
        self.ball_smooth = self.ball_raw.copy() if self.ball_smooth is None else \
            self.ball_smooth + a * (self.ball_raw - self.ball_smooth)
        p = self.ball_smooth - [0, 0, BELOW_BALL]
        r = math.hypot(p[0], p[1])
        if r > 1e-6:
            p[:2] *= np.clip(r, *REACH) / r
        p[2] = np.clip(p[2], *Z_RANGE)
        return p

    def ik(self, p_target, iters=6, damping=0.05):
        """Damped least squares: paddle face centre to p_target, paddle normal straight up. Spin is left free."""
        d, m = self.ik_data, self.m
        q = self.q_ik.copy()
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jacSite(m, d, jacp, jacr, self.site)
            J = np.vstack([jacp[:, self.dadr], jacr[:, self.dadr]])
            normal = d.site_xmat[self.site].reshape(3, 3)[:, 2]
            err = np.concatenate([p_target - d.site_xpos[self.site], np.cross(normal, [0, 0, 1])])
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), err)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.qlo, self.qhi)
        self.q_ik = q
        return float(np.linalg.norm(err[:3]))

    def step(self, now, dt):
        """Update the commanded joint angles. Returns IK position error, m (None if holding still)."""
        ik_err = None
        if self.fresh(now):
            self.target = self.paddle_target(dt)
            ik_err = self.ik(self.target)
        # Never jump: move the command towards the IK answer no faster than QD_MAX (ARM.md 12 rule 5).
        self.q_cmd += np.clip(self.q_ik - self.q_cmd, -QD_MAX * dt, QD_MAX * dt)
        return ik_err


def fake_ball(t):
    """A slow figure-8 in front of the cameras, camera frame (X right, Y down, Z forward)."""
    return [0.25 * math.sin(0.5 * t), -0.10 + 0.08 * math.sin(1.0 * t), 1.0 + 0.15 * math.cos(0.5 * t)]


def drop_ball(m, d, pos):
    """Put the sim ball at pos, at rest."""
    joint = m.body_jntadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "ball")]
    qa, va = m.jnt_qposadr[joint], m.jnt_dofadr[joint]
    d.qpos[qa:qa + 7] = [*pos, 1, 0, 0, 0]
    d.qvel[va:va + 6] = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--cam-pos", type=float, nargs=3, default=CAM_POS_DEFAULT,
                    help="camera bar position in the robot frame, m (default %(default)s)")
    ap.add_argument("--demo", action="store_true", help="fake ball, no cameras needed")
    ap.add_argument("--drop-every", type=float, default=0.0, help="drop the sim ball every N s (0: only on d)")
    ap.add_argument("--headless", type=float, metavar="SECONDS", help="run without a window and print numbers")
    args = ap.parse_args()

    m = build_model(args.cam_pos)
    d = mujoco.MjData(m)
    f = Follower(m, args.cam_pos)
    d.qpos[f.qadr] = Q_START
    d.ctrl[:6] = Q_START
    mujoco.mj_forward(m, d)
    ghost = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "ghost")]
    face = f.site

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    sock.setblocking(False)

    frame_dt = 1 / 60
    n_sub = max(1, round(frame_dt / m.opt.timestep))
    n_msgs, t_print, t_drop = 0, 0.0, 0.0
    drop_requested = False

    def tick(now):
        nonlocal n_msgs, t_print, t_drop, drop_requested
        while True:  # drain the socket; only the newest ball position matters
            try:
                msg = json.loads(sock.recv(4096))
            except BlockingIOError:
                break
            if msg.get("type") == "ball":
                f.on_ball(msg["p"], now)
                n_msgs += 1
            elif msg.get("type") == "drop":
                drop_requested = True
        if args.demo:
            f.on_ball(fake_ball(now), now)
        if args.drop_every and now - t_drop > args.drop_every:
            drop_requested, t_drop = True, now
        if drop_requested:
            above_paddle = d.site_xpos[face] + [0, 0, 0.25]
            drop_ball(m, d, f.ball_raw if f.fresh(now) else above_paddle)
            drop_requested = False

        if f.fresh(now):
            d.mocap_pos[ghost] = f.ball_raw
        ik_err = f.step(now, frame_dt)
        d.ctrl[:6] = f.q_cmd
        for _ in range(n_sub):
            mujoco.mj_step(m, d)

        if now - t_print >= 1.0:
            t_print = now
            paddle = d.site_xpos[face]
            if f.target is not None and f.fresh(now):
                track = np.linalg.norm(paddle - f.target)
                print(f"t {now:6.1f}  udp {n_msgs:4d}/s  ball {np.round(f.ball_raw, 3)}  paddle {np.round(paddle, 3)}"
                      f"  paddle-to-target {track * 1000:5.1f} mm  ik {ik_err * 1000 if ik_err else 0:4.1f} mm")
            else:
                print(f"t {now:6.1f}  waiting for ball data on udp port {args.port} ...")
            n_msgs = 0

    if args.headless:
        t0 = time.perf_counter()
        while (start := time.perf_counter()) - t0 < args.headless:
            tick(start - t0)
            time.sleep(max(0.0, frame_dt - (time.perf_counter() - start)))
        return

    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [0.0, 0.45, 0.45]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.2, -60, -20
        t0 = time.perf_counter()
        while v.is_running():
            start = time.perf_counter()
            with v.lock():
                tick(start - t0)
            v.sync()
            time.sleep(max(0.0, frame_dt - (time.perf_counter() - start)))


if __name__ == "__main__":
    main()
