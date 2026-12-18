"""Pick-and-place demo: the Lite 6 lifts the can off the travel plate in the left third and sets it down in the middle.

A demo on the scene as it stands in bouncer/pickplace/scene.py, cell dimensions from the CAD; it gets re-planned once
the cell is measured. The motion is planned before the run: inverse kinematics for each pose, straight tool-centre
lines for the approach, lift, set-down and back-off, joint-space moves for the rest, and a check that the arm and
gripper touch nothing in the cell at every planned pose. The run is then simulated with physics: the arm follows the
plan through its position actuators and the gripper holds the can by friction alone.

Sequence: home -> above the can -> down to it -> close -> lift -> carry over the place mark -> set down -> open ->
back off -> home. Approach, lift, set-down and back-off run along the tool axis, which is upright or leans up to
30 deg away from the arm.

Planning and simulation only: nothing here talks to the real arm, and the cell it plans in is unverified
(docs/measurements-to-verify.md).

Run:  python -m bouncer pick-demo           (viewer; the demo repeats until the window is closed)
      python -m bouncer pick-demo --check   (headless: plans, simulates once, prints what happened; exit status 1
                                             unless the can ends on its mark with no other contact, CHECK_* below)
"""

import argparse
import math
import time

import mujoco
import numpy as np

from bouncer.pickplace import scene as sc

PAD_UP = 0.130       # m, pad centres this far up the can when it is gripped. Lower, the can's top runs into the
                     # gripper body: at 0.110 the body's collision hull is 12 mm into the can; 0.125 is the lowest clear
PAD_BACK = 0.030     # m, pad centres sit this far back from the tcp along the tool axis
APPROACH = 0.12      # m back along the tool axis before the grasp and after the release
LIFT = 0.10          # m back along the tool axis with the can before carrying it
SET_DOWN_GAP = 0.003  # m, can bottom above the plate when it is let go
LINE_STEP = 0.005    # m between IK solutions on straight-line moves
LINE_SPEED = 0.10    # m/s tool-centre speed on straight-line moves
JOINT_SPEED = 0.8    # rad/s for the fastest joint on joint-space moves
MAX_TILT_DEG = 30    # the tool may lean this far from straight down
GRIP_CLOSE_S, GRIP_OPEN_S, SETTLE_S = 1.0, 0.6, 0.4

# What --check calls "the can ends on its mark" (CLAUDE.md section 5): tolerances on the simulated run, so a change
# that breaks the pick fails the check while the small drift of a retuned plan doesn't. Not measured values.
CHECK_OFF_MM = 5.0       # can centre from the place mark, horizontally
CHECK_HEIGHT_MM = 2.0    # can centre above or below standing on the plate
CHECK_TILT_DEG = 2.0     # can axis from upright


def _is_arm(name):
    return name.startswith(("link", "gripper/"))


def _wrap(q):
    """Joints 1, 4 and 6 turn +-360 deg; bring them within +-180 so later moves have room either way."""
    q = np.array(q, float)
    q[[0, 3, 5]] = (q[[0, 3, 5]] + math.pi) % (2 * math.pi) - math.pi
    return q


def _slerp(q0, q1, s):
    dot = float(np.dot(q0, q1))
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(dot)
    return (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.flatten())
    return q


def _mat(q):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q)
    return R.reshape(3, 3)


def tool_rotation(xy_world, tilt):
    """Tool frame for a grasp at xy: the tool axis (z) points down, leaning `tilt` rad away from the arm's base axis;
    the pads close along y, which is horizontal and square to the line from the base, so they stay vertical."""
    u = np.array([*xy_world, 0.0])
    u /= np.linalg.norm(u)
    z = np.array([math.sin(tilt) * u[0], math.sin(tilt) * u[1], -math.cos(tilt)])
    y = np.array([-u[1], u[0], 0.0])
    return np.column_stack([np.cross(y, z), y, z])


class Kinematics:
    """The arm and gripper in the cell without the can, for IK and for checking poses against the cell."""

    def __init__(self):
        spec = sc.build_spec()
        spec.delete(spec.body("can"))
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        self.tcp = self.m.site("gripper/tcp").id
        self.lo, self.hi = self.m.jnt_range[:6, 0], self.m.jnt_range[:6, 1]
        self.arm = {i for i in range(self.m.nbody) if _is_arm(self.m.body(i).name)}

    def fk(self, q):
        self.d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.tcp].copy(), self.d.site_xmat[self.tcp].reshape(3, 3).copy()

    def ik(self, p, R, q0, iters=300):
        m, d, q = self.m, self.d, np.array(q0, float)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            d.qpos[:6] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            Rc = d.site_xmat[self.tcp].reshape(3, 3)
            e = np.concatenate([p - d.site_xpos[self.tcp], 0.5 * sum(np.cross(Rc[:, i], R[:, i]) for i in range(3))])
            if np.linalg.norm(e[:3]) < 5e-4 and np.linalg.norm(e[3:]) < 5e-3:
                return q, True
            mujoco.mj_jacSite(m, d, jp, jr, self.tcp)
            J = np.vstack([jp[:, :6], jr[:, :6]])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.lo, self.hi)
        return q, False

    def contacts(self, q):
        """Names of cell parts the arm or gripper touches at q (gripper open)."""
        m, d = self.m, self.d
        d.qpos[:] = 0
        d.qpos[:6] = q
        mujoco.mj_forward(m, d)
        hits = set()
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if c.dist < 0 and (b1 in self.arm) != (b2 in self.arm):
                hits.add(m.geom(c.geom2 if b1 in self.arm else c.geom1).name)
        return hits


SEEDS = [np.array([0, a, b, c, e, 0]) for a in (0.2, 0.7, 1.2) for b in (0.8, 1.6, 2.4) for c in (0, math.pi)
         for e in (0.8, 1.6, -1.0)]


def grasp_pose(kin, cell_xy, z_pad, tilts=range(0, MAX_TILT_DEG + 1, 5)):
    """First tilt (deg) in `tilts` with a clear grasp pose and a clear approach pose APPROACH back along the tool
    axis. Returns (tcp position, rotation, joint angles, tilt in deg)."""
    w = sc.cell_to_world(*cell_xy, 0)[:2]
    for tdeg in tilts:
        R = tool_rotation(w, math.radians(tdeg))
        p = np.array([*w, z_pad]) + PAD_BACK * R[:, 2]
        for s in SEEDS:
            s = s.copy()
            s[0] = math.atan2(w[1], w[0])
            q, ok = kin.ik(p, R, s)
            q = _wrap(q)
            if not ok or kin.contacts(q):
                continue
            q2, ok2 = kin.ik(p - APPROACH * R[:, 2], R, q)
            if ok2 and not kin.contacts(q2):
                return p, R, q, tdeg
    raise RuntimeError(f"no clear grasp at cell {cell_xy} with a tilt in {list(tilts)} deg")


class Plan:
    """Segments of (duration s, joint samples (n, 6), gripper ctrl at start, at end, label)."""

    def __init__(self, kin, q_start):
        self.kin, self.q, self.grip, self.segments = kin, np.array(q_start, float), 0.0, []

    def _check(self, samples, label):
        for q in samples[1:]:
            hits = self.kin.contacts(q)
            if hits:
                raise RuntimeError(f"{label}: arm or gripper touches {sorted(hits)}")

    def joint_move(self, q_to, label):
        samples = np.linspace(self.q, q_to, 50)
        self._check(samples, label)
        dur = max(0.8, np.abs(q_to - self.q).max() / JOINT_SPEED)
        self.segments.append((dur, samples, self.grip, self.grip, label))
        self.q = np.array(q_to, float)

    def line_move(self, p_to, R_to, label):
        p0, R0 = self.kin.fk(self.q)
        q0, q1 = _quat(R0), _quat(R_to)
        n = max(2, math.ceil(np.linalg.norm(p_to - p0) / LINE_STEP))
        samples, q = [self.q], self.q
        for i in range(1, n + 1):
            s = i / n
            q_new, ok = self.kin.ik(p0 + s * (p_to - p0), _mat(_slerp(q0, q1, s)), q)
            if not ok:
                raise RuntimeError(f"{label}: IK fails {s:.0%} of the way")
            if np.abs(q_new - q).max() > 0.15:
                raise RuntimeError(f"{label}: joints jump {np.abs(q_new - q).max():.2f} rad {s:.0%} of the way")
            samples.append(q_new)
            q = q_new
        samples = np.array(samples)
        self._check(samples, label)
        dur = max(0.6, np.linalg.norm(p_to - p0) / LINE_SPEED, np.abs(samples[-1] - samples[0]).max() / JOINT_SPEED)
        self.segments.append((dur, samples, self.grip, self.grip, label))
        self.q = samples[-1]

    def gripper(self, ctrl, dur, label):
        self.segments.append((dur, np.array([self.q, self.q]), self.grip, ctrl, label))
        self.grip = ctrl

    def hold(self, dur, label):
        self.segments.append((dur, np.array([self.q, self.q]), self.grip, self.grip, label))

    @property
    def duration(self):
        return sum(s[0] for s in self.segments)

    def at(self, t):
        """Arm joint targets and gripper ctrl at time t; minimum-jerk timing within each segment."""
        for dur, samples, g0, g1, label in self.segments:
            if t <= dur:
                s = t / dur
                s = s * s * s * (10 - 15 * s + 6 * s * s)
                x = s * (len(samples) - 1)
                i = min(int(x), len(samples) - 2)
                return samples[i] + (x - i) * (samples[i + 1] - samples[i]), g0 + s * (g1 - g0), label
            t -= dur
        dur, samples, g0, g1, label = self.segments[-1]
        return samples[-1], g1, label


def plan(q_home):
    kin = Kinematics()
    plate_top = sc.PLATE[1][2]
    p_pick, R_pick, q_pick, tilt_pick = grasp_pose(kin, sc.CAN["cell_xy"], plate_top + PAD_UP)
    # The can turns with the gripper, so it is set down at the tilt it was picked up with, or it would not stand.
    p_place, R_place, q_place, tilt_place = grasp_pose(kin, sc.PLACE_CELL_XY, plate_top + PAD_UP + SET_DOWN_GAP,
                                                       tilts=[tilt_pick])
    q_above, ok = kin.ik(p_pick - APPROACH * R_pick[:, 2], R_pick, q_pick)
    assert ok
    q_above = _wrap(q_above)

    pl = Plan(kin, q_home)
    pl.hold(SETTLE_S, "settle")
    pl.joint_move(q_above, "to above the can")
    pl.line_move(p_pick, R_pick, "down to the can")
    pl.gripper(255, GRIP_CLOSE_S, "close")
    pl.hold(SETTLE_S, "grip settles")
    # Lift and set down along the tool axis: at the can's spot the arm is near full stretch, and a straight-up lift
    # runs joint 2 into its limit within 4 cm, while backing out along the leaning tool also draws the can inward.
    pl.line_move(p_pick - LIFT * R_pick[:, 2], R_pick, "lift")
    # The carry is a straight tool line if it can be; near the wrist singularity (joint 5 at 0) joints 4 and 6 may
    # have to spin, and then it runs in joint space instead.
    carry = "straight line"
    try:
        pl.line_move(p_place - LIFT * R_place[:, 2], R_place, "carry")
    except RuntimeError:
        carry = "joint space"
        q_over, ok = kin.ik(p_place - LIFT * R_place[:, 2], R_place, pl.q, iters=1000)
        if not ok:
            raise RuntimeError("carry: no IK solution above the place mark near the lifted pose") from None
        pl.joint_move(q_over, "carry")
    pl.line_move(p_place, R_place, "set down")
    pl.gripper(0, GRIP_OPEN_S, "open")
    pl.line_move(p_place - APPROACH * R_place[:, 2], R_place, "back off")
    pl.joint_move(np.array(q_home, float), "home")
    pl.hold(1.0, "done")
    ends = {label: samples[-1] for _, samples, _, _, label in pl.segments}
    info = {"tilt_pick": tilt_pick, "tilt_place": tilt_place,
            "q_pick_deg": np.degrees(ends["down to the can"]).round(1),
            "q_place_deg": np.degrees(ends["set down"]).round(1), "carry": carry}
    return pl, info


def reset(m, d):
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)


class Monitor:
    """What touched what during the run, and where the can went."""

    def __init__(self, m):
        self.m = m
        self.arm = {i for i in range(m.nbody) if _is_arm(m.body(i).name)}
        self.can = m.body("can").id
        self.plate = m.geom("travel_plate").id
        self.events = {}          # (label, a, b) -> deepest penetration, m
        self.can_z_max = -1.0

    def step(self, d, label):
        m = self.m
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            arm1, arm2 = b1 in self.arm, b2 in self.arm
            can1, can2 = b1 == self.can, b2 == self.can
            if arm1 == arm2 and not (can1 or can2):
                continue                                  # arm with itself, or cell with cell
            if (arm1 or arm2) and (can1 or can2):
                continue                                  # the gripper on the can is the point
            if (can1 or can2) and self.plate in (c.geom1, c.geom2):
                continue                                  # the can standing on the plate
            names = tuple(sorted(m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2)))
            key = (label, *names)
            self.events[key] = max(self.events.get(key, 0), -c.dist)
        self.can_z_max = max(self.can_z_max, d.xpos[self.can][2])


def run(m, d, pl, viewer=None):
    """Simulate the plan once from home; returns the Monitor. With a viewer, paces to real time."""
    reset(m, d)
    mon = Monitor(m)
    arm_act = [m.actuator(f"joint{i}").id for i in range(1, 7)]
    grip_act = m.actuator("gripper").id
    # The arm's position actuators are PD servos (force = kp (ctrl - q) - kv qdot) and lag a moving target by about
    # kv/kp = 0.1 s. Leading the target by kv/kp times the planned velocity removes the lag.
    lead = -m.actuator_biasprm[arm_act, 2] / m.actuator_gainprm[arm_act, 0]
    dt = m.opt.timestep
    t_wall = time.perf_counter()
    while d.time < pl.duration:
        q, g, label = pl.at(d.time)
        q_dot = (pl.at(d.time + dt)[0] - pl.at(max(0.0, d.time - dt))[0]) / (2 * dt)
        d.ctrl[arm_act] = q + lead * q_dot
        d.ctrl[grip_act] = g
        mujoco.mj_step(m, d)
        mon.step(d, label)
        if viewer is not None:
            if not viewer.is_running():
                return mon
            viewer.sync()
            lag = d.time - (time.perf_counter() - t_wall)
            if lag > 0:
                time.sleep(lag)
    return mon


def check_failures(off_mm, height_mm, tilt_deg, events):
    """Why the run fails --check, [] if it passes: the can off its mark (CHECK_*), or any contact other than
    gripper-can and can-plate (events, as Monitor.events)."""
    failures = []
    if not off_mm <= CHECK_OFF_MM:
        failures.append(f"the can ends {off_mm:.1f} mm from the place mark (at most {CHECK_OFF_MM} mm)")
    if not abs(height_mm) <= CHECK_HEIGHT_MM:
        failures.append(f"the can ends {height_mm:+.1f} mm off standing on the plate (at most {CHECK_HEIGHT_MM} mm)")
    if not tilt_deg <= CHECK_TILT_DEG:
        failures.append(f"the can ends tilted {tilt_deg:.1f} deg (at most {CHECK_TILT_DEG} deg)")
    if events:
        failures.append(f"{len(events)} contacts other than gripper-can and can-plate")
    return failures


def report(m, d, pl, info, mon):
    """Print what happened; -> exit status: 0 if the run passes --check, 1 if not."""
    can = d.body("can")
    start = sc.cell_to_world(*sc.CAN["cell_xy"], sc.PLATE[1][2] + sc.CAN["h"] / 2)
    target = sc.cell_to_world(*sc.PLACE_CELL_XY, sc.PLATE[1][2] + sc.CAN["h"] / 2)
    up = d.xmat[can.id].reshape(3, 3)[:, 2]
    print(f"plan: {len(pl.segments)} segments, {pl.duration:.1f} s; grasp tilt {info['tilt_pick']} deg at the can,"
          f" {info['tilt_place']} deg at the place mark")
    print(f"  carry as a {info['carry']}; joints at the grasp (deg) {info['q_pick_deg'].tolist()},"
          f" at the set-down {info['q_place_deg'].tolist()}")
    off_mm = float(np.linalg.norm(d.xpos[can.id][:2] - target[:2])) * 1000
    height_mm = float(d.xpos[can.id][2] - target[2]) * 1000
    tilt_deg = math.degrees(math.acos(float(np.clip(up[2], -1.0, 1.0))))   # NaN stays NaN (fails the check)
    print(f"can: lifted {(mon.can_z_max - start[2]) * 1000:.0f} mm at most; ends {off_mm:.1f} mm"
          f" from the place mark, {height_mm:+.1f} mm in height, tilted {tilt_deg:.1f} deg")
    if mon.events:
        print("contacts other than gripper-can and can-plate:")
        for (label, a, b), depth in sorted(mon.events.items()):
            print(f"  during '{label}': {a} / {b}, up to {depth * 1000:.1f} mm deep")
    else:
        print("contacts other than gripper-can and can-plate: none")
    failures = check_failures(off_mm, height_mm, tilt_deg, mon.events)
    print("check: " + ("; ".join(failures) if failures else "passed"))
    return 1 if failures else 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer pick-demo", description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="plan and simulate once headless, then print what happened")
    args = ap.parse_args(argv)
    m = sc.build()
    d = mujoco.MjData(m)
    reset(m, d)
    pl, info = plan(d.qpos[:6].copy())
    if args.check:
        mon = run(m, d, pl)
        return report(m, d, pl, info, mon)
    from mujoco import viewer as mj_viewer
    with mj_viewer.launch_passive(m, d) as viewer:
        while viewer.is_running():
            run(m, d, pl, viewer)


if __name__ == "__main__":
    main()
