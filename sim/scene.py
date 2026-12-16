"""MuJoCo scene (arm, paddle, ball), inverse kinematics, the working pose and the motion-envelope monitor.

Arms (`PhysicsConfig.arm`, table ARMS): "lite6", the UFACTORY Lite 6 (the default since 2026-12-15); "ur10e", the
lab arm the earlier passes were built around (2026-12-14); and "ur5e", the model of the first three passes. Configs
saved for the UR arms carry their arm and load as it, so their runs repeat exactly.

The cell (`PhysicsConfig.cell`, `--cell`): the arm on its riser in the cell of workspace_bounds/bounds.yaml. The
keep-out boxes are drawn as see-through boxes in the base frame (the world frame) and the floor moves down to the
cell's floor. They are for looking at; like every geom here they have collisions off.

The arm is not simulated dynamically: every physics step the world sets its joint angles and speeds from the
command-path model, so the Menagerie model only provides kinematics, geometry and the viewer. The ball is a free
body with contacts off, because ball-paddle impacts are resolved by the analytic law in impact.py.

Paddle mounts (`PhysicsConfig.mount`):
    clamp   (default) a light printed clamp on the flange holds the paddle by its handle, laid out like the Hand-E
            mount below but short and light: the Lite 6 carries 600 g, and the Hand-E alone weighs 1.07 kg.
    hande   a Robotiq Hand-E on the flange holds a standard flat paddle by its straight handle. The
            gripper axis runs along the handle and the fingers close on the handle's two flat faces, so the face
            normal is the fingers' closing axis (the gripper's X) and the blade sticks out beyond the fingertips.
    flange  the first version: a disc a few mm off the flange, face normal along the tool axis.
Either way the `paddle_face` site sits at the face centre with z out of the face and x along the handle, away
from the gripper.

Envelope rules for the stroke (ARM.md section 12, rule 9), with per-arm numbers in ARMS: elbow inside its range
(UR: +/-160 deg; Lite 6: 10 deg inside its joint limits), wrist 2 (UR wrist_2, Lite 6 joint5) at least 20 deg from
its singularity at 0 and inside its range, every joint inside the model's joint limits, short of full extension
(reach_max), and clear of the cylinder around the base axis (inner_r).
"""

import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
MENAGERIE = ROOT / "third_party/mujoco_menagerie"
BOUNDS = ROOT / "workspace_bounds/bounds.yaml"
UR_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
             "wrist_3_joint"]
ARM_JOINTS = UR_JOINTS                                         # kept for the spike scripts' UR naming
Q_START = np.array([-math.pi / 2, -math.pi / 2, math.pi / 2, math.pi / 2, -math.pi / 2, 0.0])  # UR: flange up
FLANGE_QUAT = np.array([-1.0, 1.0, 0.0, 0.0]) / math.sqrt(2)  # UR Menagerie attachment_site: z out of the flange
_UR_BODIES = {"shoulder": "upper_arm_link", "elbow": "forearm_link", "wrist3": "wrist_3_link", "reach": None}
# UR IK seeds: the flange-up start with the wrist joints turned in quarter turns, so every wrist branch is tried
_UR_SEEDS = [[-math.pi / 2, -math.pi / 2, math.pi / 2, w1, -math.pi / 2, w3]
             for w1 in np.radians([-90, 0, 90, 180]) for w3 in np.radians([-90, 0, 90, 180])]
# Lite 6 IK seeds: base turned to face +y, upper arm leaning forward, elbow bent, wrist joints 4 and 6 in quarter
# turns and joint 5 either side of its singularity
_LITE6_SEEDS = [[math.pi / 2, 0.4, 2.2, w4, s5 * 1.0, w6]
                for w4 in np.radians([-90, 0, 90, 180]) for s5 in (-1, 1) for w6 in np.radians([-90, 0, 90, 180])]
# Per arm: Menagerie model, joint and body names, the flange (position and frame in the last link, z out of the
# flange), IK seeds and the envelope numbers. The joint speed and acceleration clamps are in CommandPathConfig
# (Lite 6 by default; UR configs carry their own).
# UR10e: Menagerie's attachment_site sits 0.100 m out, the UR5e's d6; UR's UR10e d6 is 0.11655 m (ROS2 description,
# config/ur10e/default_kinematics.yaml), so the flange and everything on it are placed at 0.11655 m here.
# reach_max: shoulder centre to flange, the datasheet reach (UR10e 1300 mm, UR5e 850 mm). With the wrist joints
# turned outward the flange can get further than that (full stretch 1.351 m UR10e, 0.958 m UR5e in these models).
# Lite 6 (Menagerie ufactory_lite6, from UFACTORY's xarm_ros2 URDF): shoulder 0.2435 m above the base, upper arm
# 0.2002 m, forearm 0.087 m across and 0.2276 m along, wrist centre (joint5) to flange 0.0625 m; the
# attachment_site is the flange centre with z out of it. UFACTORY's reach, 440 mm, is shoulder to wrist centre at
# full stretch (0.4439 m in the model), so the reach rule measures the wrist centre (link5) here and stops 2 cm
# short, which keeps the elbow bent by at least ~30 deg. Joint limits (datasheet, as in the model): J2 +/-150,
# J3 -3.5..300, J5 +/-124 deg. Payload 600 g; joint speed 180 deg/s, joint acceleration 1145 deg/s^2, TCP speed
# 500 mm/s (docs.lite6.ufactory.cc, Preface and Technical Specifications).
ARMS = {
    "lite6": {"scene": MENAGERIE / "ufactory_lite6/scene.xml",
              "joints": [f"joint{i}" for i in range(1, 7)],
              "bodies": {"shoulder": "link2", "elbow": "link3", "wrist3": "link6", "reach": "link5"},
              "flange_pos": [0.0, 0.0, 0.0], "flange_quat": [1.0, 0.0, 0.0, 0.0], "reach_max": 0.42,
              "elbow": (math.radians(-3.5 + 10), math.radians(300 - 10)), "wrist2_max": math.radians(124 - 10),
              "inner_r": 0.12, "seeds": _LITE6_SEEDS},
    "ur10e": {"scene": MENAGERIE / "universal_robots_ur10e/scene.xml", "joints": UR_JOINTS, "bodies": _UR_BODIES,
              "flange_pos": [0.0, 0.11655, 0.0], "flange_quat": FLANGE_QUAT.tolist(), "reach_max": 1.30,
              "elbow": (-math.radians(160), math.radians(160)), "wrist2_max": math.radians(160), "inner_r": 0.30,
              "seeds": _UR_SEEDS},
    "ur5e": {"scene": MENAGERIE / "universal_robots_ur5e/scene.xml", "joints": UR_JOINTS, "bodies": _UR_BODIES,
             "flange_pos": [0.0, 0.100, 0.0], "flange_quat": FLANGE_QUAT.tolist(), "reach_max": 0.85,
             "elbow": (-math.radians(160), math.radians(160)), "wrist2_max": math.radians(160), "inner_r": 0.30,
             "seeds": _UR_SEEDS},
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
          "blade_t": 0.010, "mass": 0.17}
# Handle clamp for the Lite 6 (a design, not built): a 12 mm plate on the flange and two 40 mm jaws, 8 mm thick and
# 30 mm wide, that hold the handle's last 40 mm; ~80 g printed. With the paddle ~250 g, the centre of mass ~0.12 m
# out from the flange.
CLAMP = {"plate": 0.012, "plate_r": 0.0315, "jaw_len": 0.040, "jaw_t": 0.008, "jaw_w": 0.030, "mass": 0.08}
CLAMP["tip"] = CLAMP["plate"] + CLAMP["jaw_len"]


def paddle_layout(mount):
    """Where the paddle sits along the tool axis for a gripping mount: butt (handle end), the held part's middle,
    the face centre and the paddle's centre of mass, m from the flange."""
    butt, tip = (HANDE["finger_base"] + 0.0055, HANDE["tip"]) if mount == "hande" else (CLAMP["plate"], CLAMP["tip"])
    P = PADDLE
    return {"butt": butt, "grip_z": (butt + tip) / 2, "face_z": butt + P["handle_len"] + P["blade_len"] / 2,
            "com_z": butt + P["handle_len"] + 0.03, "tip": tip}


PADDLE.update({k: v for k, v in paddle_layout("hande").items() if k != "tip"})    # the Hand-E layout, as before
COLUMN = {"start": 0.03, "len": 0.35, "r": 0.06}   # space above the face the ball needs: from 3 cm to 38 cm up,
                                                   # 6 cm radius (ball plus its sideways wander)

ELBOW_MAX = math.radians(160)        # UR elbow rule (ARMS "elbow" holds each arm's range)
WRIST2_MIN = math.radians(20)        # from the wrist singularity at 0 (and, on the UR, at +/-180 deg)
INNER_R = 0.30                       # UR: minimum distance of the tool from the base axis, m (ARMS "inner_r")

# Stroke range the working pose must keep inside the envelope (vertical, lateral, tilt)
STROKE_DZ, STROKE_DXY, STROKE_TILT = 0.06, 0.05, math.radians(6)


def _mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def build_model(physics, paddle_radius=0.075, ball=True):
    spec_arm = ARMS[physics.arm]
    flange_pos = np.array(spec_arm["flange_pos"], float)
    flange_quat = np.array(spec_arm["flange_quat"], float)
    spec = mujoco.MjSpec.from_file(str(spec_arm["scene"]))
    spec.add_numeric(name="reach_max", data=[spec_arm["reach_max"]])
    spec.add_text(name="arm", data=physics.arm)
    spec.option.timestep = physics.dt
    spec.option.gravity = [0, 0, -physics.g]
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720     # offscreen video size
    wrist = spec.body(spec_arm["bodies"]["wrist3"])
    wrist.add_site(name="flange", pos=flange_pos)
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, flange_quat)
    Rt = rot.reshape(3, 3)                       # tool frame (x, y, z = out of the flange) in the last link

    def tool(name, gtype, size, pos_t, R_local=np.eye(3), rgba=(0.6, 0.6, 0.62, 1)):
        wrist.add_geom(name=name, type=gtype, size=list(size) + [0] * (3 - len(size)),
                       pos=flange_pos + Rt @ np.asarray(pos_t, float), quat=_mat2quat(Rt @ R_local),
                       rgba=list(rgba), mass=0)

    if physics.mount == "flange":
        axis = Rt[:, 2]
        wrist.add_geom(name="paddle", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[paddle_radius, PADDLE_HALF_T, 0],
                       pos=flange_pos + axis * PADDLE_HALF_T, quat=flange_quat, rgba=[0.8, 0.15, 0.15, 1], mass=0)
        wrist.add_site(name="paddle_face", pos=flange_pos + axis * 2 * PADDLE_HALF_T, quat=flange_quat)
    else:
        H, P = HANDE, {**PADDLE, **paddle_layout(physics.mount)}
        cyl, box = mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_BOX
        if physics.mount == "hande":
            top = H["finger_base"]
            tool("hande_coupling", cyl, [H["body_r"], H["coupling"] / 2], [0, 0, H["coupling"] / 2],
                 rgba=(0.2, 0.2, 0.2, 1))
            tool("hande_body", cyl, [H["body_r"], (top - 0.024 - H["coupling"]) / 2],
                 [0, 0, (top - 0.024 + H["coupling"]) / 2])
            tool("hande_housing", box, [0.033, 0.031, 0.012], [0, 0, top - 0.012])
            fx = P["handle_t"] / 2 + H["finger_t"] / 2
            for side, sx in (("a", 1), ("b", -1)):
                tool(f"hande_finger_{side}", box, [H["finger_t"] / 2, H["finger_w"] / 2, (H["tip"] - top) / 2],
                     [sx * fx, 0, (H["tip"] + top) / 2], rgba=(0.15, 0.15, 0.15, 1))
        elif physics.mount == "clamp":
            C = CLAMP
            tool("clamp_plate", cyl, [C["plate_r"], C["plate"] / 2], [0, 0, C["plate"] / 2], rgba=(0.2, 0.2, 0.2, 1))
            fx = P["handle_t"] / 2 + C["jaw_t"] / 2
            for side, sx in (("a", 1), ("b", -1)):
                tool(f"clamp_jaw_{side}", box, [C["jaw_t"] / 2, C["jaw_w"] / 2, C["jaw_len"] / 2],
                     [sx * fx, 0, C["plate"] + C["jaw_len"] / 2], rgba=(0.15, 0.15, 0.15, 1))
        else:
            raise ValueError(f"unknown mount {physics.mount!r}")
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
    if physics.cell:
        add_cell(spec)
    for g in spec.geoms:              # no collisions anywhere: the arm is kinematic, impacts are analytic
        g.contype, g.conaffinity = 0, 0
    if ball:
        b = spec.worldbody.add_body(name="ball", pos=[0, 0.5, 0.6])
        b.add_freejoint()
        b.add_geom(name="ball", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[physics.ball_r, 0, 0],
                   mass=physics.ball_mass, rgba=[1, 1, 1, 1], contype=0, conaffinity=0)
    return spec.compile()


def add_cell(spec, path=BOUNDS):
    """The keep-out boxes of the workspace bounds (base frame = world frame), see-through orange, in geom group 1;
    the scene's floor moves to the cell's floor plane."""
    bounds = yaml.safe_load(Path(path).read_text())
    floor = next(p for p in bounds["planes"] if p["name"] == "floor")
    spec.geom("floor").pos = floor["point"]
    for box in bounds["keep_out"]:
        lo, hi = np.array(box["min"], float), np.array(box["max"], float)
        spec.worldbody.add_geom(name=f"cell_{box['name']}", type=mujoco.mjtGeom.mjGEOM_BOX, size=(hi - lo) / 2,
                                pos=(hi + lo) / 2, rgba=[0.95, 0.55, 0.15, 0.35], group=1, mass=0)


class Arm:
    """Index bookkeeping and kinematics helpers for the six arm joints of a compiled model."""

    def __init__(self, m):
        self.m = m
        tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXT, "arm")
        self.name = m.text_data[m.text_adr[tid]:m.text_adr[tid] + m.text_size[tid] - 1].decode()
        self.spec = ARMS[self.name]
        body = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in self.spec["joints"]]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.qrange = np.array([m.jnt_range[j] for j in jids])
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "paddle_face")
        b = self.spec["bodies"]
        self.shoulder, self.elbow, self.wrist3 = body(b["shoulder"]), body(b["elbow"]), body(b["wrist3"])
        self.reach_body = None if b["reach"] is None else body(b["reach"])   # None: the reach rule uses the flange
        self.flange_pos = m.site_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "flange")].copy()  # last link
        self.reach_max = float(m.numeric("reach_max").data[0])
        self.seeds = [np.array(s, float) for s in self.spec["seeds"]]
        self.d = mujoco.MjData(m)                          # private data for IK and envelope kinematics
        self.jacp, self.jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ball_column")
        self.column = cid if cid >= 0 else None
        if self.column is not None:                        # what must stay out of the ball's space: arm and gripper
            self.column_mocap = m.body_mocapid[m.geom_bodyid[cid]]
            names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
            self.obstacles = [g for g in range(m.ngeom)
                              if m.geom_group[g] == 3 or names[g].startswith(("hande_", "clamp_"))]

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

    def wrap(self, q):
        """Joint angles turned by whole turns into the joint ranges where that is possible (the Lite 6's elbow runs
        -3.5..300 deg), else to +/-180 deg."""
        out = wrap_q(q)
        for i, (lo, hi) in enumerate(self.qrange):
            if hi - lo < 2 * math.pi and not lo <= out[i] <= hi and lo <= out[i] + 2 * math.pi <= hi:
                out[i] += 2 * math.pi
        return out

    def envelope(self, q):
        """Margins at q (positive = inside): elbow, wrist 2, joint limits (rad), reach, inner cylinder (m)."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        qw = self.wrap(q)
        w2 = abs(math.remainder(q[4], 2 * math.pi))
        elo, ehi = self.spec["elbow"]
        flange = d.xpos[self.wrist3] + d.xmat[self.wrist3].reshape(3, 3) @ self.flange_pos
        reach_pt = flange if self.reach_body is None else d.xpos[self.reach_body]
        face = d.site_xpos[self.site]
        out = {
            "elbow": min(qw[2] - elo, ehi - qw[2]),
            "wrist2": min(w2 - WRIST2_MIN, self.spec["wrist2_max"] - w2),
            "limits": float(np.min(np.minimum(qw - self.qrange[:, 0], self.qrange[:, 1] - qw))),
            "reach": self.reach_max - float(np.linalg.norm(reach_pt - d.xpos[self.shoulder])),
            "inner": min(float(np.hypot(*face[:2])), float(np.hypot(*flange[:2]))) - self.spec["inner_r"],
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


SEEDS = [np.array(s, float) for s in _UR_SEEDS]       # UR seeds; Arm.seeds holds each arm's own


def margin_score(w):
    """One number to rank poses: the smallest margin, each scaled to a comfortable size (20 deg, 10 cm, 5 cm)."""
    scale = {"elbow": math.radians(20), "wrist2": math.radians(20), "limits": math.radians(20), "reach": 0.10,
             "inner": 0.10, "column": 0.05}
    return min(w[k] / scale[k] for k in w)


def best_ik(arm, face, n=(0, 0, 1), heading_deg=None):
    """Face centre at `face`, normal n, handle along heading_deg (if given): the converged IK solution with the
    best envelope margins over the arm's seeds, joint angles wrapped (Arm.wrap). None if no seed converges."""
    h = None if heading_deg is None else heading_vec(heading_deg)
    best = None
    for seed in arm.seeds:
        q, ep, er, _ = arm.ik(np.asarray(face, float), n, seed, iters=200, h_target=h)
        if ep < 1e-6 and er < 1e-6:
            q = arm.wrap(q)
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


SPEED_PROBE = 0.25     # m/s: a TCP speed limit the lab may set (not known yet); the share of time above it is reported.
                       # The Lite 6's own TCP speed limit is 0.5 m/s (peak_tcp_speed shows how close a run gets).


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
                               "limits_deg": math.degrees(self.worst["limits"]),
                               "reach_m": self.worst["reach"], "inner_m": self.worst["inner"],
                               "column_m": self.worst.get("column")},
                "violation": any(v < 0 for v in self.worst.values())}
