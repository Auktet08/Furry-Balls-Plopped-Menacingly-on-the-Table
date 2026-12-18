"""MuJoCo model of the UFACTORY Lite 6 with its paddle, plus the kinematics everything else uses: forward and inverse
kinematics of the paddle face, the envelope rules, and the working-pose search.

Model: the Menagerie `ufactory_lite6` (from UFACTORY's xarm_ros2 URDF) with a handle clamp on the flange holding a
standard flat paddle, and a free ball. The arm is not simulated dynamically: the world sets its joint angles and
speeds every physics step (from the arm-response model), so the model provides kinematics, geometry and the viewer.
The ball has contacts off, because ball-paddle impacts are resolved by the analytic law in bouncer/bounce/sim/impact.py.

Paddle mount (the user's plan, 2026-12-18, not built; docs/measurements-to-verify.md): a JOOLA Carbon Control whose
handle lies along the outside of the wrist, on link6's +x side, pointing back towards link5, held with zip ties, with
the bottom edge of the blade level with the flange face. The blade sticks out past the flange, off the tool axis by
link6's radius plus half the handle. 180 g (retailer listing), centre of mass 50 mm up the blade from its bottom
edge (measured by the user); a printed flange mount comes later. The Lite 6 carries 600 g. The `paddle_face` site
sits at the face centre on the blade's outer side (away from the wrist), with z out of the face and x along the
handle towards the blade's tip.

The cell (`PhysicsConfig.cell`): the keep-out boxes of workspace_bounds/bounds.yaml drawn see-through in the base
frame (= the world frame) and the floor moved to the cell's floor. For looking at only.

Envelope rules (ARM): elbow (joint 3) at least 10 deg inside its limits (-3.5..300 deg), wrist (joint 5) at least
20 deg from its singularity at 0 and 10 deg inside +/-124 deg, every joint inside its range, the wrist centre
(link5) at most 0.42 m from the shoulder (UFACTORY's 440 mm reach less 2 cm, which keeps the elbow bent), and the
face and flange outside a 0.12 m cylinder around the base axis.

Lite 6 facts (docs.lite6.ufactory.cc, "Preface" and "Technical Specifications"): payload 600 g; joint speed
180 deg/s; joint acceleration up to 1145 deg/s^2; TCP speed 500 mm/s; reach 440 mm; J2 +/-150, J3 -3.5..300,
J5 +/-124 deg.
"""

import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

from bouncer import paths

MENAGERIE = paths.MENAGERIE
BOUNDS = paths.BOUNDS
SCENE_XML = MENAGERIE / "ufactory_lite6/scene.xml"
JOINTS = [f"joint{i}" for i in range(1, 7)]

# IK seeds: base turned to face +y, upper arm leaning forward, elbow bent, wrist joints 4 and 6 in quarter turns and
# joint 5 either side of its singularity.
IK_SEEDS = [np.array([math.pi / 2, 0.4, 2.2, w4, s5 * 1.0, w6])
            for w4 in np.radians([-90, 0, 90, 180]) for s5 in (-1, 1) for w6 in np.radians([-90, 0, 90, 180])]

ARM = {"elbow_range": (math.radians(-3.5 + 10), math.radians(300 - 10)),   # joint 3, with its 10 deg margins
       "wrist_min": math.radians(20),                                     # joint 5 from its singularity at 0
       "wrist_max": math.radians(124 - 10),                               # ... and inside its +/-124 deg range
       "reach_max": 0.42,                                                 # wrist centre from the shoulder, m
       "inner_r": 0.12}                                                   # face and flange from the base axis, m

# The JOOLA Carbon Control (retailer listings: 25.5 to 26 cm overall, 15 to 15.5 cm wide, a ~10 cm handle, 180 g;
# the user: centre of mass 150 mm from the handle's end, 50 mm from the blade's bottom edge). The handle's width and
# thickness and the blade's thickness are typical sizes, not measured.
PADDLE = {"handle_len": 0.100, "handle_w": 0.030, "handle_t": 0.024, "blade_len": 0.155, "blade_r": 0.075,
          "blade_t": 0.010, "mass": 0.18, "com_up_blade": 0.050}
# The mount, in the flange frame (z out of the flange face, m): the handle lies on link6's outside along +x, from the
# flange plane back along -z; the blade's bottom edge is at the flange plane. wrist_r is link6's radius in the
# Menagerie model, not measured. Zip ties and the later printed mount aren't modelled.
MOUNT = {"wrist_r": 0.0386}
MOUNT["handle_x"] = MOUNT["wrist_r"] + PADDLE["handle_t"] / 2             # handle and blade mid-plane, off the axis
LAYOUT = {"face_x": MOUNT["handle_x"] + PADDLE["blade_t"] / 2,             # the outer face
          "face_z": PADDLE["blade_len"] / 2,                               # face centre past the flange face
          "com_z": PADDLE["com_up_blade"]}
PAYLOAD = {"mass": PADDLE["mass"], "com": [MOUNT["handle_x"], 0.0, LAYOUT["com_z"]]}   # for set_tcp_load (kg; m,
                                                                                       # flange frame)
COLUMN = {"start": 0.03, "len": 0.35, "r": 0.06}   # space above the face the ball needs: from 3 cm to 38 cm up,
                                                   # 6 cm radius (ball plus its sideways wander)

# Stroke range the working pose must keep inside the envelope (vertical, lateral, tilt)
STROKE_DZ, STROKE_DXY, STROKE_TILT = 0.06, 0.05, math.radians(6)

_model_cache = {}


def _mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def model_for(physics):
    """The compiled model for these physics settings, built once per process."""
    key = (physics.dt, physics.g, physics.ball_r, physics.ball_mass, physics.paddle_radius, physics.cell)
    if key not in _model_cache:
        _model_cache[key] = build_model(physics)
    return _model_cache[key]


def build_model(physics, ball=True):
    spec = mujoco.MjSpec.from_file(str(SCENE_XML))
    spec.option.timestep = physics.dt
    spec.option.gravity = [0, 0, -physics.g]
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720     # offscreen video size
    wrist = spec.body("link6")
    wrist.add_site(name="flange", pos=[0, 0, 0])       # the flange face is at link6's origin, z out of it

    def tool(name, gtype, size, pos, R_local=np.eye(3), rgba=(0.6, 0.6, 0.62, 1)):
        wrist.add_geom(name=name, type=gtype, size=list(size) + [0] * (3 - len(size)), pos=list(pos),
                       quat=_mat2quat(R_local), rgba=list(rgba), mass=0)

    cyl, box = mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_BOX
    P, L, x = PADDLE, LAYOUT, MOUNT["handle_x"]
    tool("paddle_handle", box, [P["handle_t"] / 2, P["handle_w"] / 2, P["handle_len"] / 2],
         [x, 0, -P["handle_len"] / 2], rgba=(0.75, 0.6, 0.4, 1))
    R_blade = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)      # blade cylinder axis along tool x
    tool("paddle", cyl, [physics.paddle_radius + 0.0025, P["blade_t"] / 2], [x, 0, L["face_z"]], R_blade,
         rgba=(0.8, 0.15, 0.15, 1))
    tool("paddle_rubber", cyl, [physics.paddle_radius, 0.0005], [L["face_x"], 0, L["face_z"]], R_blade,
         rgba=(0.05, 0.05, 0.05, 1))
    R_site = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], float)       # site x = tool z (towards the tip), z = tool x
    wrist.add_site(name="paddle_face", pos=[L["face_x"], 0, L["face_z"]], quat=_mat2quat(R_site))
    column = spec.worldbody.add_body(name="ball_column", mocap=True)
    column.add_geom(name="ball_column", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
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
    """The six arm joints of a compiled model: forward and inverse kinematics of the paddle face, Jacobian, envelope.
    Has its own MjData, so it never disturbs the world's."""

    def __init__(self, m):
        self.m = m
        body = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.qrange = np.array([m.jnt_range[j] for j in jids])
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "paddle_face")
        self.flange_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "flange")
        self.shoulder, self.elbow, self.wrist_centre = body("link2"), body("link3"), body("link5")
        self.d = mujoco.MjData(m)
        self.jacp, self.jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ball_column")
        self.column = cid
        self.column_mocap = m.body_mocapid[m.geom_bodyid[cid]]
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
        self.obstacles = [g for g in range(m.ngeom) if m.geom_group[g] == 3 or names[g] == "paddle_handle"]

    def fk(self, q):
        """Face centre and rotation (columns: face x = handle, y, normal) for joint angles q."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        return d.site_xpos[self.site].copy(), d.site_xmat[self.site].reshape(3, 3).copy()

    def flange_pose(self, q):
        """Flange centre and rotation (z out of the flange) for joint angles q."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        return d.site_xpos[self.flange_site].copy(), d.site_xmat[self.flange_site].reshape(3, 3).copy()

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
            R_target = np.column_stack([hx, np.cross(n_target, hx), n_target])
        for k in range(iters):
            J = self.jac(q)
            p = self.d.site_xpos[self.site]
            R = self.d.site_xmat[self.site].reshape(3, 3)
            if h_target is None:
                err_rot = np.cross(R[:, 2], n_target)
            else:
                err_rot = 0.5 * sum(np.cross(R[:, i], R_target[:, i]) for i in range(3))
            e = np.concatenate([p_target - p, err_rot])
            ep, er = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
            if ep < tol_p and er < tol_r:
                return q, ep, er, k
            q = q + J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), e)
        return q, ep, er, iters

    def wrap(self, q):
        """Joint angles turned by whole turns into the joint ranges where that is possible (joint 3 runs
        -3.5..300 deg), else to +/-180 deg."""
        out = wrap_q(q)
        for i, (lo, hi) in enumerate(self.qrange):
            if hi - lo < 2 * math.pi and not lo <= out[i] <= hi and lo <= out[i] + 2 * math.pi <= hi:
                out[i] += 2 * math.pi
        return out

    def envelope(self, q, with_column=True):
        """Margins at q (positive = inside): elbow, wrist, joint limits (rad); reach, inner cylinder, ball column
        (m). The guard uses the cheap ones every tick (with_column=False)."""
        d = self.d
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        qw = self.wrap(q)
        wrist = abs(math.remainder(q[4], 2 * math.pi))
        elo, ehi = ARM["elbow_range"]
        flange = d.site_xpos[self.flange_site]
        face = d.site_xpos[self.site]
        out = {
            "elbow": min(qw[2] - elo, ehi - qw[2]),
            "wrist": min(wrist - ARM["wrist_min"], ARM["wrist_max"] - wrist),
            "limits": float(np.min(np.minimum(qw - self.qrange[:, 0], self.qrange[:, 1] - qw))),
            "reach": ARM["reach_max"] - float(np.linalg.norm(d.xpos[self.wrist_centre] - d.xpos[self.shoulder])),
            # math.hypot, not np.hypot: NumPy's came out one digit different on GitHub's runners than on the lab
            # machine (2026-12-18); Python computes its own from operations every CPU rounds the same way.
            "inner": min(math.hypot(*face[:2]), math.hypot(*flange[:2])) - ARM["inner_r"],
        }
        if with_column:
            out["column"] = self.column_clearance()
        return out

    def column_clearance(self, centre=None):
        """Smallest gap between the arm or clamp and the space the ball needs above the face (a vertical capsule over
        the face centre, or centred at `centre`), for the pose already in self.d. Negative = in the ball's way."""
        d, face = self.d, self.d.site_xpos[self.site]
        d.mocap_pos[self.column_mocap] = face + [0, 0, COLUMN["start"] + COLUMN["len"] / 2] if centre is None \
            else centre
        d.mocap_quat[self.column_mocap] = [1, 0, 0, 0]
        mujoco.mj_kinematics(self.m, d)
        return min(mujoco.mj_geomDistance(self.m, d, self.column, g, 1.0, None) for g in self.obstacles)


def heading_vec(heading_deg):
    """Horizontal unit vector of a handle heading (degrees from the robot's +x, counter-clockwise)."""
    a = math.radians(heading_deg)
    return np.array([math.cos(a), math.sin(a), 0.0])


def tilted_normal(tilt_x, tilt_y):
    """Unit normal tilted by tilt_x about world x and tilt_y about world y from vertical."""
    n = np.array([math.sin(tilt_y) * math.cos(tilt_x), -math.sin(tilt_x), math.cos(tilt_y) * math.cos(tilt_x)])
    return n / np.linalg.norm(n)


def wrap_q(q):
    return np.array([math.remainder(float(a), 2 * math.pi) for a in q])


def margin_score(w):
    """One number to rank poses: the smallest margin, each scaled to a comfortable size (20 deg, 10 cm, 5 cm)."""
    scale = {"elbow": math.radians(20), "wrist": math.radians(20), "limits": math.radians(20), "reach": 0.10,
             "inner": 0.10, "column": 0.05}
    return min(w[k] / scale[k] for k in w)


def best_ik(arm, face, n=(0, 0, 1), heading_deg=None):
    """Face centre at `face`, normal n, handle along heading_deg (if given): the converged IK solution with the
    best envelope margins over the seeds, joint angles wrapped. None if no seed converges."""
    h = None if heading_deg is None else heading_vec(heading_deg)
    best = None
    for seed in IK_SEEDS:
        q, ep, er, _ = arm.ik(np.asarray(face, float), n, seed, iters=200, h_target=h)
        if ep < 1e-6 and er < 1e-6:
            q = arm.wrap(q)
            score = margin_score(arm.envelope(q))
            if best is None or score > best[0]:
                best = (score, q)
    return None if best is None else best[1]


_start_q_cache = {}


def start_q(m, face, heading_deg, normal=(0.0, 0.0, 1.0)):
    """The arm's joint angles with the face at `face` (normal `normal`, handle at heading_deg): best_ik, cached."""
    key = (id(m), tuple(np.round(face, 9)), heading_deg, tuple(np.round(normal, 12)))
    if key not in _start_q_cache:
        arm = Arm(m)
        q = best_ik(arm, face, heading_deg=heading_deg)
        if q is None:
            raise ValueError(f"no IK solution for the face at {face}")
        q, ep, er, _ = arm.ik(np.asarray(face, float), normal, q, iters=200, h_target=heading_vec(heading_deg))
        _start_q_cache[key] = q
    return _start_q_cache[key].copy()


def pose_margins(arm, face, heading_deg=None, q0=None):
    """IK the working point and the corners of the stroke range (handle heading held); the worst envelope margins
    over all of them. -> (q0, worst margins) or (None, None)."""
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


def search_working_pose(m, radii=(0.30, 0.35, 0.40, 0.45), heights=np.arange(0.10, 0.41, 0.05),
                        headings=(0.0, 45.0, 90.0, 135.0, 180.0)):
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


SPEED_PROBE = 0.25     # m/s: a TCP speed limit the lab may set; the share of time above it is reported


class EnvelopeMonitor:
    """Per-run peaks of the arm's actual motion: joint speeds, TCP and elbow speed, TCP acceleration, worst margins,
    the Jacobian's condition number and the share of ticks with the TCP above SPEED_PROBE. Fed once per tick."""

    def __init__(self, arm, dt):
        self.arm, self.dt = arm, dt
        self.v_prev = None
        self.v = self.a = np.zeros(3)                      # latest TCP velocity and acceleration
        self.peak = {"qd": np.zeros(6), "tcp_speed": 0.0, "elbow_speed": 0.0, "tcp_acc": 0.0, "cond": 0.0}
        self.worst = {k: np.inf for k in ("elbow", "wrist", "limits", "reach", "inner", "column")}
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
                               "wrist_deg": math.degrees(self.worst["wrist"]),
                               "limits_deg": math.degrees(self.worst["limits"]),
                               "reach_m": self.worst["reach"], "inner_m": self.worst["inner"],
                               "column_m": self.worst["column"]},
                "violation": any(v < 0 for v in self.worst.values())}
