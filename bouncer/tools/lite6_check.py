"""Read-only check of the real Lite 6 against our MuJoCo model, before Lite6Backend ever streams to it.

    .venv/bin/python -m bouncer lite6-check --ip 192.168.1.185   # the real arm (nothing moves)
    .venv/bin/python -m bouncer lite6-check --fake               # the test double (bouncer/robot/fake_xarm.py)

It never moves the arm and never changes its mode, state or settings: it only connects, reads and disconnects
(one SDK side effect we cannot avoid: on connect the SDK itself clears a pending controller *warning*, not an
error; x3/base.py _check_version). What it prints:

  1. the arm: firmware, axis and device type (a Lite 6 is 6, 9), mode, state, error and warn codes, and its current
     TCP offset and payload (is the offset zero = flange, our paddle face, or something else?)
  2. joint angles (a blocking get_servo_angle), checked against the model's joint ranges, and the guard's view of
     them and of the start pose: wrist distance from its singularity, joint-limit margins (bouncer.robot.guard)
  3. the arm's own TCP pose (get_position) against our forward kinematics at the same angles, for the TCP the arm's
     offset defines (and the flange and the face for reference): difference in mm and degrees
  4. the roll/pitch/yaw convention: the same TCP pose read as RPY and as axis-angle (get_position_aa, which has no
     convention); RPY read as Rz Ry Rx (lite6_backend.rpy_to_matrix, our assumption) must match it
  5. the controller's forward kinematics (get_forward_kinematics: a computation on the controller, no motion) at
     the start pose and at the start pose with each joint turned +/-30 deg, against ours: this checks every joint's
     zero and direction, which the current pose alone cannot (a reversed joint sitting near 0 looks fine). On a
     mismatch it fits the joint zero offsets that would explain it. Its orientations are more evidence for 4
  6. the start pose Lite6Backend.connect() moves to: the joint travel from here, the time at the start speed,
     where the face centre will be (our model, and the controller's kinematics with our face offset), and whether
     the move's path (straight in joint space) keeps the paddle, flange, elbow and wrist outside the cell's
     keep-out boxes and above its floor (workspace_bounds/bounds.yaml, with its margins)

Verdict: PASS when the arm is a Lite 6 without a controller error, the model matches the arm within POS_TOL_MM and
ANG_TOL_DEG in sections 3 and 5, nothing contradicts our RPY convention, the start pose is inside the guard's limits
and the start move's path is clear of the cell; otherwise CHECK, with the reasons.
Exit code 0 for PASS, 1 for CHECK. A convention no pose could test is a note, not a CHECK: it only affects the arm's
reported TCP orientation.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from bouncer import scene
from bouncer.bounce.config import RunConfig
from bouncer.config import GuardConfig, Lite6Config
from bouncer.geometry import rotvec_to_matrix
from bouncer.robot.guard import joint_margins_deg
from bouncer.robot.lite6 import LITE6_AXIS, LITE6_DEVICE_TYPE, matrix_to_rpy, rpy_to_matrix, tcp_offset_from_model

POS_TOL_MM = 5.0          # model vs arm TCP position. The model's link lengths (xarm_ros2 URDF) differ from the
                          # Lite 6 datasheet's by up to 1 mm per link; a wrong joint zero or direction is ~100 mm
ANG_TOL_DEG = 1.0         # ... and orientation (link lengths don't change it; a joint error shows 1:1)
CONVENTION_TOL_DEG = 0.1  # RPY vs axis-angle readings of the same pose (both from the controller, arm still)
OFFSET_MATCH_MM, OFFSET_MATCH_DEG = 0.5, 0.5    # a TCP offset "is" zero / our face offset within these
REPORT_AGREE_DEG = 0.5    # report-thread angles vs a blocking read (the arm is still)
SWEEP_DEG = 30.0          # joint perturbation of the controller-FK sweep
NEAR_ZERO_DEG = 10.0      # a joint this close to 0 can't reveal a reversed direction at the current pose
FAKE_POSE_DEG = [20.0, -10.0, 120.0, 30.0, 60.0, -40.0]   # --fake: where the fake arm stands (a generic pose)
REPORT_SETTLE_S = 1.0     # real arm: wait for the first 5 Hz 'rich' report (TCP offset, payload, mode, state)
MODES = {0: "position", 1: "servo", 2: "joint teach", 4: "joint velocity", 5: "cartesian velocity",
         6: "joint online planning", 7: "cartesian online planning"}
STATES = {0: "ready", 1: "moving", 2: "ready (sleeping)", 3: "paused", 4: "stopped", 5: "stopped"}


def rpy_to_matrix_xyz(roll, pitch, yaw):
    """The other common reading of roll/pitch/yaw: R = Rx(roll) Ry(pitch) Rz(yaw)."""
    return rpy_to_matrix(roll, 0, 0) @ rpy_to_matrix(0, pitch, 0) @ rpy_to_matrix(0, 0, yaw)


def angle_between_deg(Ra, Rb):
    """The rotation angle between two rotation matrices, degrees."""
    c = (np.trace(np.asarray(Ra).T @ np.asarray(Rb)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def model_tcp(arm, q, offset):
    """Our model's TCP for joint angles q (rad) and a TCP offset [mm, rad] (rpy_to_matrix convention).
    -> (position mm, rotation)."""
    p_flange, R_flange = arm.flange_pose(np.asarray(q, float))
    return p_flange * 1000.0 + R_flange @ np.asarray(offset[:3], float), R_flange @ rpy_to_matrix(*offset[3:6])


def pose_from_reading(pose):
    """[x, y, z mm, roll, pitch, yaw rad] as the controller reports it -> (position mm, rotation)."""
    return np.asarray(pose[:3], float), rpy_to_matrix(*pose[3:6])


def pose_error(a, b):
    """(position mm, rotation) pairs -> (distance mm, angle deg)."""
    return float(np.linalg.norm(a[0] - b[0])), angle_between_deg(a[1], b[1])


def offset_kind(offset, face_offset):
    """'flange' (zero offset), 'face' (our tcp_offset_from_model) or 'other'."""
    def same(a, b):
        return (np.linalg.norm(np.subtract(a[:3], b[:3])) < OFFSET_MATCH_MM
                and angle_between_deg(rpy_to_matrix(*a[3:6]), rpy_to_matrix(*b[3:6])) < OFFSET_MATCH_DEG)
    if same(offset, [0.0] * 6):
        return "flange"
    return "face" if same(offset, face_offset) else "other"


def _deg_list(q):
    return "  ".join(f"{math.degrees(v):8.2f}" for v in q)


def _pose_row(label, pose):
    p, R = pose
    return f"  {label:<26}{p[0]:9.1f}{p[1]:9.1f}{p[2]:9.1f}   " + "".join(
        f"{math.degrees(a):8.2f}" for a in matrix_to_rpy(R))


def run_check(api, arm, q_start, lite6_cfg=None, guard_cfg=None, out=print):
    """The whole check against a connected XArmAPI (real or fake; created with is_radian=True). Read-only.
    -> {"pass": bool, "reasons": [...], "notes": [...], plus the main numbers}."""
    lite6_cfg = lite6_cfg if lite6_cfg is not None else Lite6Config()
    guard_cfg = guard_cfg if guard_cfg is not None else GuardConfig()
    speed = lite6_cfg.start_speed_deg_s
    reasons, notes, result = [], [], {}
    face_offset = tcp_offset_from_model(arm)

    out("== Lite 6 read-only check (nothing here moves the arm or changes its settings) ==")
    if not api.connected:
        out("not connected")
        return {"pass": False, "reasons": ["not connected"], "notes": []}

    # 1. The arm and its settings.
    is_lite6 = (api.axis, api.device_type) == (LITE6_AXIS, LITE6_DEVICE_TYPE)
    out(f"arm:       firmware {api.version}  (v{'.'.join(map(str, api.version_number))}), axis {api.axis}, "
        f"device type {api.device_type} -> {'a Lite 6' if is_lite6 else 'NOT a Lite 6'}")
    if not is_lite6:
        reasons.append(f"not a Lite 6 (axis {api.axis}, device type {api.device_type})")
    code, (error, warn) = api.get_err_warn_code()
    out(f"status:    mode {api.mode} ({MODES.get(api.mode, '?')}), state {api.state} "
        f"({STATES.get(api.state, '?')}), controller error {error}, warn {warn}"
        + (f"  [get_err_warn_code code {code}]" if code else ""))
    if error:
        reasons.append(f"controller error {error}: Lite6Backend.connect refuses to start until it is cleared")
    if warn:
        notes.append(f"controller warning {warn} (Lite6Backend.connect clears warnings)")
    offset = [float(v) for v in api.tcp_offset]
    kind = offset_kind(offset, face_offset)
    out("TCP offset: [{:.1f}, {:.1f}, {:.1f}] mm, rpy [{:.1f}, {:.1f}, {:.1f}] deg -> {}".format(
        *offset[:3], *(math.degrees(a) for a in offset[3:]),
        {"flange": "zero: the TCP is the flange", "face": "our paddle face (tcp_offset_from_model)",
         "other": "NEITHER zero nor our paddle face"}[kind]))
    out("            (ours: [{:.1f}, {:.1f}, {:.1f}] mm, rpy [{:.1f}, {:.1f}, {:.1f}] deg)".format(
        *face_offset[:3], *(math.degrees(a) for a in face_offset[3:])))
    if kind == "other":
        notes.append("the arm's TCP offset is neither zero nor our face offset (set elsewhere, e.g. UFACTORY Studio)")
    load = api.tcp_load
    out(f"payload:   {load[0]} kg at {list(load[1])} mm   (ours: {lite6_cfg.payload_kg} kg at "
        f"{list(lite6_cfg.payload_com_mm)} mm, set by Lite6Backend.connect)")
    result.update(error=error, warn=warn, tcp_offset_kind=kind)

    # 2. Joint angles, ranges and the guard's view.
    code, angles = api.get_servo_angle(is_radian=True)
    if code:
        reasons.append(f"get_servo_angle failed (code {code})")
        return _verdict(out, reasons, notes, result)
    q = np.array(angles[:6], float)
    result["q"] = q
    out("\njoints (deg)        " + "".join(f"{'J' + str(i + 1):>10}" for i in range(6)))
    out("  arm (read)        " + "  ".join(f"{math.degrees(v):8.2f}" for v in q))
    q_report = np.array(api.angles[:6], float)
    gap = math.degrees(float(np.max(np.abs(q_report - q))))
    out(f"  report thread     {_deg_list(q_report)}   (max {gap:.2f} deg from the read)")
    if gap > REPORT_AGREE_DEG:
        notes.append(f"report-thread angles are {gap:.2f} deg from a direct read (arm moving, or a stale report)")
    lo, hi = arm.qrange[:, 0], arm.qrange[:, 1]
    out("  model range lo    " + _deg_list(lo))
    out("  model range hi    " + _deg_list(hi))
    outside = [i + 1 for i in range(6) if not lo[i] <= q[i] <= hi[i]]
    if outside:
        reasons.append(f"joint(s) {outside} outside the model's range: zero or direction conventions differ?")
    g = guard_cfg
    for label, qq in (("arm now", q), ("start pose", q_start)):
        m = joint_margins_deg(arm, qq)
        reach = arm.envelope(qq, with_column=False)["reach"]
        ok = (m["wrist_deg"] >= g.wrist_singular_margin_deg and m["limits_deg"] >= g.joint_limit_margin_deg
              and reach >= g.reach_margin)
        out(f"guard ({label}): wrist {m['wrist_deg']:.1f} deg from singular (needs {g.wrist_singular_margin_deg}), "
            f"nearest joint limit {m['limits_deg']:.1f} deg (needs {g.joint_limit_margin_deg}), reach margin "
            f"{100 * reach:.1f} cm (needs {100 * g.reach_margin:.0f}) -> {'inside' if ok else 'OUTSIDE'} the guard's "
            f"limits")
        if not ok and label == "start pose":
            reasons.append("the start pose is outside the guard's limits")

    # 3. The arm's TCP pose vs our forward kinematics at the same angles.
    out("\nTCP pose at these angles     x mm     y mm     z mm      roll   pitch     yaw (deg)")
    code, pose = api.get_position(is_radian=True)
    if code:
        reasons.append(f"get_position failed (code {code})")
        return _verdict(out, reasons, notes, result)
    arm_pose = pose_from_reading(pose)
    ours = model_tcp(arm, q, offset)
    out(_pose_row("arm reports", arm_pose))
    out(_pose_row("model, TCP = arm's offset", ours))
    out(_pose_row("model flange", model_tcp(arm, q, [0.0] * 6)))
    out(_pose_row("model paddle face", model_tcp(arm, q, face_offset)))
    dp, da = pose_error(arm_pose, ours)
    result.update(tcp_pos_mm=dp, tcp_ang_deg=da)
    verdict = "PASS" if dp <= POS_TOL_MM and da <= ANG_TOL_DEG else "CHECK"
    out(f"  difference: {dp:.2f} mm, {da:.2f} deg -> {verdict} (tolerance {POS_TOL_MM} mm, {ANG_TOL_DEG} deg)")
    if verdict != "PASS":
        reasons.append(f"the arm's TCP is {dp:.1f} mm, {da:.1f} deg from our model at its current angles")

    # 4. The roll/pitch/yaw convention, from the arm alone: one pose read as RPY and as axis-angle.
    evidence = {}                         # source -> which reading of RPY fits: "zyx", "xyz", "either", "neither"
    out("\nRPY convention (our assumption, lite6_backend.rpy_to_matrix: R = Rz(yaw) Ry(pitch) Rx(roll))")
    code_aa, pose_aa = api.get_position_aa(is_radian=True)
    if code_aa:
        out(f"  get_position_aa not available (code {code_aa})")
    else:
        R_aa = rotvec_to_matrix(pose_aa[3:6])
        d_zyx = angle_between_deg(rpy_to_matrix(*pose[3:6]), R_aa)
        d_xyz = angle_between_deg(rpy_to_matrix_xyz(*pose[3:6]), R_aa)
        evidence["axis-angle reading"] = _which(d_zyx, d_xyz, CONVENTION_TOL_DEG)
        result.update(convention_zyx_deg=d_zyx, convention_xyz_deg=d_xyz)
        out(f"  current pose, RPY vs axis-angle: read as Rz.Ry.Rx {d_zyx:.3f} deg off, as Rx.Ry.Rz {d_xyz:.3f} deg off")

    # 5. The controller's forward kinematics around the start pose (a computation: nothing moves).
    sweep = [("current", q), ("start", np.array(q_start, float))]
    margin = math.radians(1.0)
    for i in range(6):
        for s in (1, -1):
            qq = np.array(q_start, float)
            qq[i] = np.clip(qq[i] + s * math.radians(SWEEP_DEG), lo[i] + margin, hi[i] - margin)
            sweep.append((f"start J{i + 1}{'+' if s > 0 else '-'}{SWEEP_DEG:.0f}", qq))
    readings, fk_failed = [], None
    for label, qq in sweep:
        code, fk = api.get_forward_kinematics(qq.tolist(), input_is_radian=True, return_is_radian=True)
        if code or len(fk) < 6:
            fk_failed = code
            break
        readings.append((label, qq, fk))
    fk_frame = None                       # what the controller's FK reports: "tcp" (offset applied) or "flange"
    if fk_failed is not None:
        notes.append(f"controller FK sweep not available (get_forward_kinematics code {fk_failed})")
        out(f"\ncontroller FK: not available (code {fk_failed})")
        near_zero = [i + 1 for i in range(6) if abs(math.degrees(q[i])) < NEAR_ZERO_DEG]
        if near_zero:
            notes.append(f"joint(s) {near_zero} are within {NEAR_ZERO_DEG} deg of 0: a reversed direction would not "
                         f"show at this pose; repeat the check at another pose")
    else:
        # Each reading against our model's TCP (the arm's offset applied) and flange; the better fit says which one
        # the controller's FK reports. Orientation also decoded as Rx.Ry.Rz, for the convention.
        def errors(offset_used):
            rows = []
            for label, qq, fk in readings:
                model = model_tcp(arm, qq, offset_used)
                dp, da = pose_error(pose_from_reading(fk), model)
                rows.append((label, dp, da, angle_between_deg(rpy_to_matrix_xyz(*fk[3:6]), model[1])))
            return rows
        score = lambda rows: max(max(r[1] / POS_TOL_MM, r[2] / ANG_TOL_DEG) for r in rows)
        rows_tcp, rows_flange = errors(offset), errors([0.0] * 6)
        fk_frame, rows = ("tcp", rows_tcp) if score(rows_tcp) <= score(rows_flange) else ("flange", rows_flange)
        out(f"\ncontroller FK vs model ({len(rows)} joint sets; the controller's FK reports "
            f"{'the TCP (offset applied)' if fk_frame == 'tcp' else 'the flange (offset NOT applied)'}):")
        for label, dp, da, _ in rows:
            out(f"  {label:<14} {dp:7.2f} mm  {da:6.2f} deg")
        wp, wa, wa_xyz = max(r[1] for r in rows), max(r[2] for r in rows), max(r[3] for r in rows)
        result.update(fk_pos_mm=wp, fk_ang_deg=wa)
        verdict = "PASS" if wp <= POS_TOL_MM and wa <= ANG_TOL_DEG else "CHECK"
        out(f"  worst: {wp:.2f} mm, {wa:.2f} deg -> {verdict}")
        if wp <= POS_TOL_MM:              # positions match, so orientation differences are about RPY alone
            evidence["controller FK sweep"] = _which(wa, wa_xyz, ANG_TOL_DEG)
        if verdict != "PASS" and evidence.get("controller FK sweep") != "xyz":
            bad = max(rows, key=lambda r: max(r[1] / POS_TOL_MM, r[2] / ANG_TOL_DEG))[0]
            reasons.append(f"controller FK differs from the model by up to {wp:.1f} mm, {wa:.1f} deg (worst: {bad}): "
                           f"joint zeros, directions or link lengths differ")
            d, rms = fit_joint_offsets(arm, readings, offset if fk_frame == "tcp" else [0.0] * 6)
            out("  best-fit joint zero offsets (deg; the arm's angle q is the model's q + offset): "
                + "  ".join(f"J{i + 1} {math.degrees(v):+.2f}" for i, v in enumerate(d))
                + f"; rms residual after the fit {rms:.2f} mm")
            if rms <= POS_TOL_MM:
                big = [f"J{i + 1} {math.degrees(v):+.1f} deg" for i, v in enumerate(d) if abs(math.degrees(v)) > 0.5]
                notes.append("the FK mismatch is explained by joint zero offsets: " + ", ".join(big))
            else:
                notes.append("the FK mismatch is not explained by joint zero offsets alone (a reversed joint "
                             "direction, different link lengths, or a TCP offset in another convention?)")

    # The convention, from whatever evidence there is.
    found = set(evidence.values())
    detail = ", ".join(f"{k}: {v}" for k, v in evidence.items()) or "no evidence"
    if "xyz" in found:
        out(f"RPY convention: the controller uses Rx.Ry.Rz ({detail}): FIX lite6_backend.rpy_to_matrix and "
            f"matrix_to_rpy before setting the TCP offset")
        reasons.append("the controller's RPY convention is Rx.Ry.Rz, not our Rz.Ry.Rx")
    elif "zyx" in found:
        out(f"RPY convention: Rz.Ry.Rx confirmed ({detail})")
    elif "neither" in found:
        out(f"RPY convention: neither reading fits ({detail})")
        reasons.append("the controller's roll/pitch/yaw fit neither Rz.Ry.Rx nor Rx.Ry.Rz")
    else:
        out(f"RPY convention: UNVERIFIED ({detail})")
        notes.append("RPY convention unverified (these poses can't tell the readings apart); check at another pose")

    # 6. The start pose Lite6Backend.connect moves to.
    q_start = np.array(q_start, float)
    travel = np.abs(q_start - q)
    out(f"\nstart pose (Lite6Backend.connect moves here in Mode 0 at {speed:.0f} deg/s, ~"
        f"{math.degrees(travel.max()) / speed:.0f} s)")
    out("  q_start (deg)     " + "  ".join(f"{math.degrees(v):8.2f}" for v in q_start))
    out("  travel (deg)      " + "  ".join(f"{math.degrees(v):8.2f}" for v in travel))
    out("  face centre, model:            [{:.1f}, {:.1f}, {:.1f}] mm".format(*model_tcp(arm, q_start, face_offset)[0]))
    reports_flange = fk_frame == "flange" or (fk_frame == "tcp" and kind == "flange")
    if reports_flange or (fk_frame == "tcp" and kind == "face"):
        p, R = pose_from_reading(readings[1][2])          # the controller's FK at q_start
        if reports_flange:
            p = p + R @ np.asarray(face_offset[:3])        # flange + our face offset
        out("  face centre, controller FK:    [{:.1f}, {:.1f}, {:.1f}] mm".format(*p))
    try:
        clearance, what, where = start_path_clearance(arm, q, q_start)
    except (OSError, KeyError, TypeError, ValueError) as e:
        notes.append(f"start-move path not checked against the cell (workspace_bounds/bounds.yaml: {e!r})")
    else:
        result["start_path_clearance_m"] = clearance
        ok = clearance >= 0
        out(f"  path (a straight line in joint space): closest approach {100 * clearance:+.1f} cm beyond the cell's "
            f"margins ({what}, {100 * where:.0f}% of the way) -> {'clear' if ok else 'INSIDE A MARGIN'}")
        if not ok:
            reasons.append(f"the start move passes within the cell's margins: {what}, {100 * where:.0f}% of the way "
                           f"(move the arm by hand/Studio to a pose nearer the start pose first)")
    return _verdict(out, reasons, notes, result)


def start_path_clearance(arm, q_from, q_to, bounds_path=scene.BOUNDS, samples=60):
    """The start move's path, as the controller's joint move interpolates it (a straight line in joint space),
    against the cell (workspace_bounds/bounds.yaml: keep-out boxes grown by their margins, and the floor plane).
    Checked points: the paddle rim (8 points), face centre, flange, elbow and wrist centre; not the links' surfaces,
    so keep the margins. -> (smallest clearance m, negative = inside a margin; what; where, 0..1 along the path)."""
    import yaml
    bounds = yaml.safe_load(Path(bounds_path).read_text())
    default = float(bounds.get("default_margin", 0.0))
    boxes = [(b["name"], np.array(b["min"], float) - b.get("margin", default),
              np.array(b["max"], float) + b.get("margin", default)) for b in bounds.get("keep_out", [])]
    planes = [(pl["name"], np.array(pl["point"], float), np.array(pl["normal"], float))
              for pl in bounds.get("planes", [])]
    r = scene.PADDLE["blade_r"]
    best = (math.inf, "", 0.0)
    for s in np.linspace(0.0, 1.0, samples):
        q = np.asarray(q_from, float) + s * (np.asarray(q_to, float) - np.asarray(q_from, float))
        c, R = arm.fk(q)
        points = [("paddle rim", c + r * (math.cos(t) * R[:, 0] + math.sin(t) * R[:, 1]))
                  for t in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
        points += [("face centre", c), ("flange", arm.flange_pose(q)[0]),
                   ("elbow", arm.d.xpos[arm.elbow].copy()), ("wrist", arm.d.xpos[arm.wrist_centre].copy())]
        for label, pt in points:
            for name, lo, hi in boxes:
                outside = np.maximum(np.maximum(lo - pt, pt - hi), 0.0)
                d = float(np.linalg.norm(outside)) if np.any(outside > 0) else float(np.max(np.maximum(lo - pt,
                                                                                                    pt - hi)))
                if d < best[0]:
                    best = (d, f"{label} to {name}", float(s))
            for name, point, normal in planes:
                d = float((pt - point) @ normal / np.linalg.norm(normal))
                if d < best[0]:
                    best = (d, f"{label} to {name}", float(s))
    return best


def fit_joint_offsets(arm, readings, offset, iters=15, mm_per_rad=100.0):
    """Joint zero offsets d (rad) that best explain the controller's FK readings, model(q + d) ~ controller(q):
    Gauss-Newton on position (mm) and orientation (rad, weighted mm_per_rad) residuals, finite-difference
    Jacobian. readings: [(label, q, [x, y, z mm, roll, pitch, yaw rad])]; offset: the TCP the readings are for.
    -> (d, rms position-equivalent residual mm after the fit)."""
    targets = [pose_from_reading(fk) for _, _, fk in readings]

    def residual(d):
        r = []
        for (_, q, _), (p_c, R_c) in zip(readings, targets):
            p_m, R_m = model_tcp(arm, q + d, offset)
            r.extend(p_m - p_c)
            r.extend(mm_per_rad * _rotvec(R_c.T @ R_m))
        return np.array(r)

    d = np.zeros(6)
    for _ in range(iters):
        r0 = residual(d)
        J = np.column_stack([(residual(d + 1e-6 * np.eye(6)[i]) - r0) / 1e-6 for i in range(6)])
        step = np.linalg.lstsq(J, -r0, rcond=None)[0]
        d = d + step
        if np.max(np.abs(step)) < 1e-9:
            break
    r = residual(d)
    return d, float(np.sqrt(np.mean(r ** 2) * 6))    # x6: per reading, like one 3-D position error


def _rotvec(R):
    """Rotation vector (axis x angle, rad) of a rotation matrix."""
    quat, v = np.zeros(4), np.zeros(3)
    mujoco.mju_mat2Quat(quat, np.asarray(R, float).reshape(9))
    mujoco.mju_quat2Vel(v, quat, 1.0)
    return v


def _which(d_zyx, d_xyz, tol):
    """Which reading of roll/pitch/yaw fits within tol: 'zyx', 'xyz', 'either' or 'neither'."""
    if d_zyx <= tol:
        return "either" if d_xyz <= tol else "zyx"
    return "xyz" if d_xyz <= tol else "neither"


def _verdict(out, reasons, notes, result):
    out("")
    for n in notes:
        out(f"note: {n}")
    if reasons:
        out("VERDICT: CHECK")
        for r in reasons:
            out(f"  - {r}")
    else:
        out("VERDICT: PASS")
    result.update({"pass": not reasons, "reasons": reasons, "notes": notes})
    return result


# -- command line ------------------------------------------------------------------------------------------------------
def make_fake_arm(arm, q, tcp="flange", joint_zero_error_deg=None):
    """The test double (bouncer/robot/fake_xarm.py) standing at joint angles q, its TCP offset zero ("flange") or our
    paddle face ("face"), its own kinematics our model's plus an optional joint zero error (deg)."""
    from bouncer.robot.fake_xarm import FakeXArmAPI
    error = None if joint_zero_error_deg is None else np.radians(joint_zero_error_deg)
    fake = FakeXArmAPI("fake", is_radian=True, kinematics=arm, joint_zero_error=error)
    fake.place(q, tcp_offset_from_model(arm) if tcp == "face" else None)
    return fake


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer lite6-check", description=__doc__.split("\n\n")[0])
    ap.add_argument("--ip", default=Lite6Config().ip, help=f"the arm's IP address (default {Lite6Config().ip})")
    ap.add_argument("--config", help="a RunConfig JSON (its control: face_nominal and heading for the start pose, the "
                                     "guard; default: the built-in defaults)")
    ap.add_argument("--fake", action="store_true", help="run against the test double instead of an arm")
    ap.add_argument("--fake-tcp", choices=("flange", "face"), default="flange", help="--fake: the fake's TCP offset")
    ap.add_argument("--fake-joint-error-deg", type=float, nargs=6, metavar="DEG",
                    help="--fake: joint zero errors of the fake arm (to see a CHECK)")
    a = ap.parse_args(argv)

    cfg = RunConfig.load(a.config) if a.config else RunConfig()
    arm = scene.Arm(scene.model_for(cfg.physics))
    q_start = scene.start_q(arm.m, cfg.control.face_nominal, cfg.control.handle_heading_deg)
    lite6_cfg = Lite6Config(ip=a.ip)
    if a.fake:
        q_fake = np.radians(FAKE_POSE_DEG)
        api = make_fake_arm(arm, q_fake, a.fake_tcp, a.fake_joint_error_deg)
    else:
        from xarm.wrapper import XArmAPI
        print(f"connecting to {a.ip} ...")
        try:
            api = XArmAPI(a.ip, is_radian=True, report_type="rich")   # rich: carries the TCP offset, payload, errors
        except Exception as e:            # the SDK raises a bare Exception when the socket won't open
            print(f"could not connect to {a.ip}: {e}")
            return 1
        time.sleep(REPORT_SETTLE_S)
    try:
        result = run_check(api, arm, q_start, lite6_cfg, cfg.control.guard)
    finally:
        api.disconnect()
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
