"""MuJoCo scene (UR10e, paddle, ball), inverse kinematics, the working pose and the motion-envelope monitor.

Arms (`PhysicsConfig.arm`, table ARMS): "ur10e", the lab arm (user, 2026-12-14), and "ur5e", the model of the
first three passes (configs saved before the UR10e load as it, so their runs repeat exactly).

The arm is not simulated dynamically: every physics step the world sets its joint angles and speeds from the
command-path model, so the Menagerie model only provides kinematics, geometry and the viewer. The ball is a free
body with contacts off, because ball-paddle impacts are resolved by the analytic law in impact.py.

Paddle mounts (`PhysicsConfig.mount`):
    hande   (default) a Robotiq Hand-E on the flange holds a standard flat paddle by its straight handle. The
            gripper axis runs along the handle and the fingers close on the handle's two flat faces, so the face
            normal is the fingers' closing axis (the gripper's X) and the blade sticks out beyond the fingertips.
    flange  the first version: a disc a few mm off the flange, face normal along the tool axis.
Either way the `paddle_face` site sits at the face centre with z out of the face and x along the handle, away
from the gripper.

Envelope rules for the stroke (ARM.md section 12, rule 9): elbow within +/-160 deg, wrist 2 well away from 0 and
+/-180 deg (wrist singularity), short of full extension (ARMS reach_max), and clear of the cylinder around the
base axis.
"""

import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MENAGERIE = ROOT / "third_party/mujoco_menagerie"
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
              "wrist_3_joint"]
Q_START = np.array([-math.pi / 2, -math.pi / 2, math.pi / 2, math.pi / 2, -math.pi / 2, 0.0])  # flange up
FLANGE_QUAT = np.array([-1.0, 1.0, 0.0, 0.0]) / math.sqrt(2)  # Menagerie attachment_site: z out of the flange
# Per arm: Menagerie model, flange centre in wrist_3_link (UR's d6) and the reach rule's limit. The joint speed
# clamps are in CommandPathConfig.qd_max (UR10e by default; UR5e configs carry their own).
# UR10e: Menagerie's attachment_site sits 0.100 m out, the UR5e's d6; UR's UR10e d6 is 0.11655 m (ROS2 description,
# config/ur10e/default_kinematics.yaml), so the flange and everything on it are placed at 0.11655 m here.
# reach_max: shoulder centre to flange, the datasheet reach (UR10e 1300 mm, UR5e 850 mm). With the wrist joints
# turned outward the flange can get further than that (full stretch 1.351 m UR10e, 0.958 m UR5e in these models).
ARMS = {
    "ur10e": {"scene": MENAGERIE / "universal_robots_ur10e/scene.xml", "flange": 0.11655, "reach_max": 1.30},
    "ur5e": {"scene": MENAGERIE / "universal_robots_ur5e/scene.xml", "flange": 0.100, "reach_max": 0.85},
}
PADDLE_HALF_T = 0.004

# Robotiq Hand-E, from its UR manual (2024-04-02), section 5.1: TCP (fingertip ends) 157 mm from the flange; the
# gripper is 146 mm tall to the fingertips without the coupling (so the coupling adds 11 mm); fingers start 100.5 mm
# above the gripper base, are 24 mm wide and 8.2 mm thick, and close along the gripper's X; body diameter 75 mm;
# 1.07 kg with coupling, centre of mass 59 mm from the flange.
HANDE = {"coupling": 0.011, "tip": 0.157, "finger_base": 0.011 + 0.1005, "finger_w": 0.024, "finger_t": 0.0082,
         "body_r": 0.0375, "mass": 1.07, "com": 0.059}
# A standard flat paddle with a straight handle (typical sizes, not measured): handle 100 x 30 x 24 mm, blade
# 158 x 152 mm, 10 mm thick with rubber, ~170 g with its centre of mass ~3 cm into the blade from the handle end.
# The handle is pushed in between the fingers to 5.5 mm short of the finger base, so the fingers hold its last 40 mm.
PADDLE = {"handle_len": 0.100, "handle_w": 0.030, "handle_t": 0.024, "blade_len": 0.158, "blade_r": 0.0775,
          "blade_t": 0.010, "mass": 0.17, "butt": HANDE["finger_base"] + 0.0055}
PADDLE["face_z"] = PADDLE["butt"] + PADDLE["handle_len"] + PADDLE["blade_len"] / 2     # face centre, tool axis
PADDLE["grip_z"] = (PADDLE["butt"] + HANDE["tip"]) / 2                                   # middle of the held part
PADDLE["com_z"] = PADDLE["butt"] + PADDLE["handle_len"] + 0.03
COLUMN = {"start": 0.03, "len": 0.35, "r": 0.06}   # space above the face the ball needs: from 3 cm to 38 cm up,
                                                   # 6 cm radius (ball plus its sideways wander)

ELBOW_MAX = math.radians(160)
WRIST2_MIN = math.radians(20)        # from 0 and from +/-180 deg
INNER_R = 0.30                       # minimum distance of the tool from the base axis, m

# Stroke range the working pose must keep inside the envelope (vertical, lateral, tilt)
STROKE_DZ, STROKE_DXY, STROKE_TILT = 0.06, 0.05, math.radians(6)


def _mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def build_model(physics, paddle_radius=0.075, ball=True):
    spec_arm = ARMS[physics.arm]
    flange_pos = np.array([0.0, spec_arm["flange"], 0.0])
    spec = mujoco.MjSpec.from_file(str(spec_arm["scene"]))
    spec.add_numeric(name="reach_max", data=[spec_arm["reach_max"]])
    spec.option.timestep = physics.dt
    spec.option.gravity = [0, 0, -physics.g]
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720     # offscreen video size
    wrist = spec.body("wrist_3_link")
    wrist.add_site(name="flange", pos=flange_pos)
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, FLANGE_QUAT)
    Rt = rot.reshape(3, 3)                       # tool frame (x, y, z = out of the flange) in wrist_3_link

    def tool(name, gtype, size, pos_t, R_local=np.eye(3), rgba=(0.6, 0.6, 0.62, 1)):
        wrist.add_geom(name=name, type=gtype, size=list(size) + [0] * (3 - len(size)),
                       pos=flange_pos + Rt @ np.asarray(pos_t, float), quat=_mat2quat(Rt @ R_local),
                       rgba=list(rgba), mass=0)

    if physics.mount == "flange":
        axis = Rt[:, 2]
        wrist.add_geom(name="paddle", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[paddle_radius, PADDLE_HALF_T, 0],
                       pos=flange_pos + axis * PADDLE_HALF_T, quat=FLANGE_QUAT, rgba=[0.8, 0.15, 0.15, 1], mass=0)
        wrist.add_site(name="paddle_face", pos=flange_pos + axis * 2 * PADDLE_HALF_T, quat=FLANGE_QUAT)
    else:
        H, P = HANDE, PADDLE
        cyl, box = mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_BOX
        top = H["finger_base"]
        tool("hande_coupling", cyl, [H["body_r"], H["coupling"] / 2], [0, 0, H["coupling"] / 2], rgba=(0.2, 0.2, 0.2, 1))
        tool("hande_body", cyl, [H["body_r"], (top - 0.024 - H["coupling"]) / 2],
             [0, 0, (top - 0.024 + H["coupling"]) / 2])
        tool("hande_housing", box, [0.033, 0.031, 0.012], [0, 0, top - 0.012])
        fx = P["handle_t"] / 2 + H["finger_t"] / 2
        for side, sx in (("a", 1), ("b", -1)):
            tool(f"hande_finger_{side}", box, [H["finger_t"] / 2, H["finger_w"] / 2, (H["tip"] - top) / 2],
                 [sx * fx, 0, (H["tip"] + top) / 2], rgba=(0.15, 0.15, 0.15, 1))
        tool("paddle_handle", box, [P["handle_t"] / 2, P["handle_w"] / 2, P["handle_len"] / 2],
             [0, 0, P["butt"] + P["handle_len"] / 2], rgba=(0.75, 0.6, 0.4, 1))
        R_blade = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)      # cylinder axis along the tool x
        tool("paddle", cyl, [P["blade_r"], P["blade_t"] / 2], [0, 0, P["face_z"]], R_blade, rgba=(0.8, 0.15, 0.15, 1))
        tool("paddle_rubber", cyl, [P["blade_r"] - 0.002, 0.0005], [P["blade_t"] / 2, 0, P["face_z"]], R_blade,
             rgba=(0.05, 0.05, 0.05, 1))
        R_site = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], float)       # site x = tool z, site z = tool x
        wrist.add_site(name="paddle_face", pos=flange_pos + Rt @ [P["blade_t"] / 2, 0, P["face_z"]],
                       quat=_mat2quat(Rt @ R_site))
        col = spec.worldbody.add_body(name="ball_column", mocap=True)
        col.add_geom(name="ball_column", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                     size=[COLUMN["r"], COLUMN["len"] / 2, 0], rgba=[0, 0, 0, 0], group=5, mass=0)
    for g in spec.geoms:              # no collisions anywhere: the arm is kinematic, impacts are analytic
        g.contype, g.conaffinity = 0, 0
    if ball:
        b = spec.worldbody.add_body(name="ball", pos=[0, 0.5, 0.6])
        b.add_freejoint()
        b.add_geom(name="ball", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[physics.ball_r, 0, 0],
                   mass=physics.ball_mass, rgba=[1, 1, 1, 1], contype=0, conaffinity=0)
    return spec.compile()


class Arm:
    """Index bookkeeping and kinematics helpers for the six arm joints of a compiled model."""

    def __init__(self, m):
        self.m = m
        jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ARM_JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "paddle_face")
        self.shoulder = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "upper_arm_link")
        self.elbow = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "forearm_link")
        self.wrist3 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wrist_3_link")
        self.flange_pos = m.site_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "flange")].copy()  # in wrist_3
        self.reach_max = float(m.numeric("reach_max").data[0])
        self.d = mujoco.MjData(m)                          # private data for IK and envelope kinematics
        self.jacp, self.jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ball_column")
        self.column = cid if cid >= 0 else None
        if self.column is not None:                        # what must stay out of the ball's space: arm and gripper
            self.column_mocap = m.body_mocapid[m.geom_bodyid[cid]]
            names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
            self.obstacles = [g for g in range(m.ngeom) if m.geom_group[g] == 3 or names[g].startswith("hande_")]

    def fk(self, q):
        """Face centre and rotation (columns: face x, y, normal) for joint angles q."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        return d.site_xpos[self.site].copy(), d.site_xmat[self.site].reshape(3, 3).copy()

    def jac(self, q):
        """6x6 Jacobian of the face site (rows: linear, angular) at q. Leaves self.d at q."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)
        mujoco.mj_jacSite(self.m, d, self.jacp, self.jacr, self.site)
        return np.vstack([self.jacp[:, self.dadr], self.jacr[:, self.dadr]])

    def ik(self, p_target, n_target, q_seed, tol_p=1e-6, tol_r=1e-6, iters=30, damping=1e-3, h_target=None):
        """Damped least squares to convergence: face centre to p_target, face normal along n_target. With h_target
        the handle (face x) also points along h_target projected onto the face plane; without it the spin about the
        normal is left free. -> (q, position error m, rotation error rad, iterations)."""
        q = np.array(q_seed, float)
        n_target = np.asarray(n_target, float) / np.linalg.norm(n_target)
        if h_target is not None:
            hx = np.asarray(h_target, float) - (np.asarray(h_target, float) @ n_target) * n_target
            hx /= np.linalg.norm(hx)
            Rt = np.column_stack([hx, np.cross(n_target, hx), n_target])
        for k in range(iters):
            J = self.jac(q)
            p = self.d.site_xpos[self.site]
            R = self.d.site_xmat[self.site].reshape(3, 3)
            if h_target is None:
                er_vec = np.cross(R[:, 2], n_target)
            else:
                er_vec = 0.5 * sum(np.cross(R[:, i], Rt[:, i]) for i in range(3))
            e = np.concatenate([p_target - p, er_vec])
            ep, er = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
            if ep < tol_p and er < tol_r:
                return q, ep, er, k
            q = q + J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), e)
        return q, ep, er, iters

    def envelope(self, q):
        """Margins at q (positive = inside): elbow, wrist 2 (rad), reach, inner cylinder (m)."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        w2 = abs(math.remainder(q[4], 2 * math.pi))
        flange = d.xpos[self.wrist3] + d.xmat[self.wrist3].reshape(3, 3) @ self.flange_pos
        face = d.site_xpos[self.site]
        out = {
            "elbow": ELBOW_MAX - abs(math.remainder(q[2], 2 * math.pi)),
            "wrist2": min(w2, math.pi - w2) - WRIST2_MIN,
            "reach": self.reach_max - float(np.linalg.norm(flange - d.xpos[self.shoulder])),
            "inner": min(float(np.hypot(*face[:2])), float(np.hypot(*flange[:2]))) - INNER_R,
        }
        if self.column is not None:
            out["column"] = self.column_clearance()
        return out

    def column_clearance(self, centre=None):
        """Smallest gap between the arm or gripper and the space the ball needs above the face (a vertical capsule
        over the face centre, or centred at `centre`), for the pose already in self.d. Negative = something is in
        the ball's way."""
        d, face = self.d, self.d.site_xpos[self.site]
        d.mocap_pos[self.column_mocap] = face + [0, 0, COLUMN["start"] + COLUMN["len"] / 2] if centre is None \
            else centre
        d.mocap_quat[self.column_mocap] = [1, 0, 0, 0]
        mujoco.mj_kinematics(self.m, d)
        return min(mujoco.mj_geomDistance(self.m, d, self.column, g, 1.0, None) for g in self.obstacles)

    def handle_dir(self, q):
        """Unit direction of the handle (face x) at q."""
        return self.fk(q)[1][:, 0]


def tilted_normal(tilt_x, tilt_y):
    """Unit normal tilted by tilt_x about world x and tilt_y about world y from vertical."""
    n = np.array([math.sin(tilt_y) * math.cos(tilt_x), -math.sin(tilt_x), math.cos(tilt_y) * math.cos(tilt_x)])
    return n / np.linalg.norm(n)


def heading_vec(heading_deg):
    """Horizontal unit vector of a handle heading (degrees from the robot's +x, counter-clockwise)."""
    a = math.radians(heading_deg)
    return np.array([math.cos(a), math.sin(a), 0.0])


def wrap_q(q):
    return np.array([math.remainder(float(a), 2 * math.pi) for a in q])


# IK seeds: the flange-up start with the wrist joints turned in quarter turns, so every wrist branch is tried
SEEDS = [np.array([-math.pi / 2, -math.pi / 2, math.pi / 2, w1, -math.pi / 2, w3])
         for w1 in np.radians([-90, 0, 90, 180]) for w3 in np.radians([-90, 0, 90, 180])]


def margin_score(w):
    """One number to rank poses: the smallest margin, each scaled to a comfortable size (20 deg, 10 cm, 5 cm)."""
    scale = {"elbow": math.radians(20), "wrist2": math.radians(20), "reach": 0.10, "inner": 0.10, "column": 0.05}
    return min(w[k] / scale[k] for k in w)


def best_ik(arm, face, n=(0, 0, 1), heading_deg=None):
    """Face centre at `face`, normal n, handle along heading_deg (if given): the converged IK solution with the
    best envelope margins over all SEEDS, joint angles wrapped to +/-180 deg. None if no seed converges."""
    h = None if heading_deg is None else heading_vec(heading_deg)
    best = None
    for seed in SEEDS:
        q, ep, er, _ = arm.ik(np.asarray(face, float), n, seed, iters=200, h_target=h)
        if ep < 1e-6 and er < 1e-6:
            q = wrap_q(q)
            sc = margin_score(arm.envelope(q))
            if best is None or sc > best[0]:
                best = (sc, q)
    return None if best is None else best[1]


def pose_margins(arm, face, heading_deg=None, q0=None):
    """IK the working point and the corners of the stroke range (handle heading held); the worst envelope
    margins over all of them. -> (q0, worst margins) or (None, None)."""
    face = np.asarray(face, float)
    h = None if heading_deg is None else heading_vec(heading_deg)
    if q0 is None:
        q0 = best_ik(arm, face, heading_deg=heading_deg)
        if q0 is None:
            return None, None
    worst = arm.envelope(q0)
    for dz in (-STROKE_DZ, STROKE_DZ):
        for dx, dy in ((0, 0), (STROKE_DXY, 0), (-STROKE_DXY, 0), (0, STROKE_DXY), (0, -STROKE_DXY)):
            for tx, ty in ((0, 0), (STROKE_TILT, 0), (-STROKE_TILT, 0), (0, STROKE_TILT), (0, -STROKE_TILT)):
                q, ep, _, _ = arm.ik(face + [dx, dy, dz], tilted_normal(tx, ty), q0, h_target=h)
                if ep > 1e-5:
                    return None, None
                for k, v in arm.envelope(q).items():
                    worst[k] = min(worst[k], v)
    return q0, worst


def search_working_pose(m, radii=(0.45, 0.50, 0.55), heights=np.arange(0.10, 0.61, 0.05), headings=(None,)):
    """Face-up working points in front of the robot (+y), for each handle heading, ranked by their worst envelope
    margin over the stroke range."""
    arm = Arm(m)
    rows = []
    for hd in headings:
        for r in radii:
            for z in heights:
                q0, w = pose_margins(arm, [0.0, r, float(z)], hd)
                if q0 is not None:
                    rows.append({"face": [0.0, r, round(float(z), 3)], "heading_deg": hd, "q": q0.tolist(),
                                 "margins": w, "score": margin_score(w)})
    rows.sort(key=lambda x: -x["score"])
    return rows


SPEED_PROBE = 0.25     # m/s: a TCP speed limit the lab may set (not known yet); the share of time above it is reported


class EnvelopeMonitor:
    """Per-run peaks of the arm's actual motion: joint speeds, TCP and elbow speed, TCP acceleration, worst margins,
    the Jacobian's condition number and the share of ticks with the TCP above SPEED_PROBE. Fed once per control
    tick."""

    def __init__(self, arm, dt):
        self.arm, self.dt = arm, dt
        self.v_prev = None
        self.v = self.a = np.zeros(3)                      # latest TCP velocity and acceleration
        self.peak = {"qd": np.zeros(6), "tcp_speed": 0.0, "elbow_speed": 0.0, "tcp_acc": 0.0, "cond": 0.0}
        self.worst = {k: np.inf for k in arm.envelope(np.zeros(6))}
        self.n = 0
        self.ticks_over_probe = 0

    def update(self, q, qd, every=5):
        self.peak["qd"] = np.maximum(self.peak["qd"], np.abs(qd))
        J = self.arm.jac(q)
        v = J[:3] @ qd
        speed = float(np.linalg.norm(v))
        self.peak["tcp_speed"] = max(self.peak["tcp_speed"], speed)
        self.ticks_over_probe += speed > SPEED_PROBE
        if self.v_prev is not None:
            self.a = (v - self.v_prev) / self.dt
            self.peak["tcp_acc"] = max(self.peak["tcp_acc"], float(np.linalg.norm(self.a)))
        self.v_prev = self.v = v
        mujoco.mj_jacBody(self.arm.m, self.arm.d, self.arm.jacp, self.arm.jacr, self.arm.elbow)
        self.peak["elbow_speed"] = max(self.peak["elbow_speed"],
                                       float(np.linalg.norm(self.arm.jacp[:, self.arm.dadr] @ qd)))
        if self.n % every == 0:
            self.peak["cond"] = max(self.peak["cond"], float(np.linalg.cond(J)))
            for k, val in self.arm.envelope(q).items():
                self.worst[k] = min(self.worst[k], val)
        self.n += 1

    def summary(self):
        return {"peak_qd": self.peak["qd"].tolist(), "peak_tcp_speed": self.peak["tcp_speed"],
                "peak_elbow_speed": self.peak["elbow_speed"], "peak_tcp_acc": self.peak["tcp_acc"],
                "max_jacobian_cond": self.peak["cond"],
                "tcp_over_speed_probe_share": self.ticks_over_probe / max(self.n, 1),
                "min_margin": {"elbow_deg": math.degrees(self.worst["elbow"]),
                               "wrist2_deg": math.degrees(self.worst["wrist2"]),
                               "reach_m": self.worst["reach"], "inner_m": self.worst["inner"],
                               "column_m": self.worst.get("column")},
                "violation": any(v < 0 for v in self.worst.values())}
