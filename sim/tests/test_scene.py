import json
import math

import mujoco
import numpy as np
import pytest

from sim import scene
from sim.config import PhysicsConfig, RunConfig

HEADING = RunConfig().handle_heading_deg


@pytest.fixture(scope="module")
def arm():
    return scene.Arm(scene.build_model(PhysicsConfig()))


@pytest.fixture(scope="module")
def working_q(arm):
    return scene.best_ik(arm, RunConfig().face, heading_deg=HEADING)


def test_working_pose_is_face_up_at_the_configured_point(arm, working_q):
    p, R = arm.fk(working_q)
    assert np.linalg.norm(p - RunConfig().face) < 1e-4
    assert math.degrees(math.acos(min(1.0, R[2, 2]))) < 0.1
    np.testing.assert_allclose(R[:, 0], scene.heading_vec(HEADING), atol=1e-4)    # handle points the set way


def test_gripper_holds_the_paddle_by_the_handle(arm, working_q):
    """The face normal is the fingers' closing axis, across the tool axis; the face centre sits along the tool axis
    beyond the fingertips by the rest of the handle and half the blade."""
    p, R = arm.fk(working_q)
    d = arm.d
    Rt = np.zeros(9)
    mujoco.mju_quat2Mat(Rt, np.array(arm.spec["flange_quat"]))
    tool_z = d.xmat[arm.wrist3].reshape(3, 3) @ Rt.reshape(3, 3)[:, 2]
    flange = d.xpos[arm.wrist3] + d.xmat[arm.wrist3].reshape(3, 3) @ arm.flange_pos
    assert abs(R[:, 2] @ tool_z) < 1e-6                                  # normal across the tool axis
    along = (p - flange) @ tool_z
    layout = scene.paddle_layout(PhysicsConfig().mount)
    assert along == pytest.approx(layout["face_z"], abs=1e-6)
    assert along - layout["tip"] > 0.12                                  # blade well clear of the clamp's jaws


def test_working_pose_keeps_every_margin_over_the_stroke_range(arm, working_q):
    q0, worst = scene.pose_margins(arm, RunConfig().face, HEADING, q0=working_q)
    assert q0 is not None
    assert set(worst) == {"elbow", "wrist2", "limits", "reach", "inner", "column"}
    assert all(v > 0 for v in worst.values())


def test_column_clearance_goes_negative_inside_the_arm(arm, working_q):
    arm.envelope(working_q)
    assert arm.column_clearance() > 0.05
    wrist = arm.d.xpos[arm.wrist3].copy()
    assert arm.column_clearance(centre=wrist) < 0


def test_ik_round_trip_on_random_targets_in_the_stroke_range(arm, working_q):
    rng = np.random.default_rng(1)
    face = np.array(RunConfig().face)
    h = scene.heading_vec(HEADING)
    q = working_q
    for _ in range(200):
        p = face + rng.uniform([-0.05, -0.05, -0.06], [0.05, 0.05, 0.06])
        n = scene.tilted_normal(*rng.uniform(-math.radians(6), math.radians(6), 2))
        q, _, _, _ = arm.ik(p, n, q, h_target=h)
        pa, R = arm.fk(q)
        assert np.linalg.norm(pa - p) < 1e-4
        assert math.degrees(math.acos(min(1.0, float(R[:, 2] @ n)))) < 0.05
        assert abs(R[:, 0] @ np.cross(n, h)) < 1e-3                       # handle stays in the n-h plane


def test_envelope_flags_elbow_near_its_joint_limits(arm, working_q):
    """Lite 6 joint3 runs -3.5..300 deg; the rule keeps it 10 deg inside."""
    for deg in (2.0, 295.0):
        q = working_q.copy()
        q[2] = math.radians(deg)
        assert arm.envelope(q)["elbow"] < 0
    assert arm.envelope(working_q)["elbow"] > 0


def test_envelope_flags_wrist2_near_its_singularity_and_its_limit(arm, working_q):
    for deg in (10.0, -118.0):
        q = working_q.copy()
        q[4] = math.radians(deg)
        assert arm.envelope(q)["wrist2"] < 0
    q = working_q.copy()
    q[1] = math.radians(155)                                             # joint2 limit is +/-150 deg
    assert arm.envelope(q)["limits"] < 0


def test_wrap_keeps_the_lite6_elbow_inside_its_range(arm):
    q = arm.wrap([0, 0, math.radians(250), 0, 0, 0])
    assert q[2] == pytest.approx(math.radians(250))


def test_ur10e_elbow_rule_is_160_deg():
    a = scene.Arm(scene.build_model(PhysicsConfig(arm="ur10e", mount="hande"), ball=False))
    q = scene.best_ik(a, [0.0, 1.15, 0.30], heading_deg=90.0)
    assert a.envelope(q)["elbow"] > 0
    q[2] = math.radians(165)
    assert a.envelope(q)["elbow"] < 0


def test_envelope_flags_target_inside_the_inner_cylinder(arm, working_q):
    q = scene.best_ik(arm, [0.0, 0.10, 0.45])
    assert q is not None
    assert arm.envelope(q)["inner"] < 0


def test_envelope_monitor_reports_a_violation(arm, working_q):
    mon = scene.EnvelopeMonitor(arm, 0.002)
    q = working_q.copy()
    q[2] = math.radians(295)
    mon.update(q, np.zeros(6), every=1)
    assert mon.summary()["violation"]


def test_model_with_ball_compiles_and_ball_starts_at_rest():
    m = scene.build_model(PhysicsConfig())
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    j = m.body("ball").jntadr[0]
    np.testing.assert_allclose(d.qpos[m.jnt_qposadr[j]:m.jnt_qposadr[j] + 3], [0, 0.5, 0.6])
    np.testing.assert_allclose(d.qvel[m.jnt_dofadr[j]:m.jnt_dofadr[j] + 6], 0)


def test_configs_saved_before_the_ur10e_load_as_the_ur5e():
    d = RunConfig().to_dict()
    del d["physics"]["arm"]
    d["command"]["qd_max"], d["face"] = math.pi, [0.0, 0.85, 0.30]       # what those configs hold
    c = RunConfig.from_dict(json.loads(json.dumps(d)))
    assert c.physics.arm == "ur5e"
    assert RunConfig.from_dict(RunConfig().to_dict()).physics.arm == "lite6"
    ur10e = RunConfig.for_arm("ur10e")
    assert RunConfig.from_dict(json.loads(json.dumps(ur10e.to_dict()))).to_dict() == ur10e.to_dict()


def test_lite6_is_the_default_with_its_datasheet_clamps_and_a_payload_inside_600_g():
    c = RunConfig()
    assert c.physics.arm == "lite6" and c.physics.mount == "clamp"
    assert c.to_dict() == RunConfig.for_arm("lite6").to_dict()
    np.testing.assert_allclose(np.degrees(c.command.qd_max), [180] * 6)
    assert math.degrees(c.command.qdd_max) == pytest.approx(1145.9, abs=1)
    assert scene.CLAMP["mass"] + scene.PADDLE["mass"] < 0.6
    a = scene.Arm(scene.build_model(c.physics, ball=False))
    np.testing.assert_allclose(a.flange_pos, 0)
    assert a.name == "lite6" and a.reach_max == 0.42
    np.testing.assert_allclose(np.degrees(a.qrange[[1, 2, 4]]), [[-150, 150], [-3.5, 300], [-124, 124]], atol=0.01)


def test_ur10e_flange_is_ur_d6_and_joint_speeds_are_the_datasheet_values():
    """Menagerie's UR10e attachment site is 0.100 m out (the UR5e's d6); UR's UR10e d6 is 0.11655 m. Base and
    shoulder 120 deg/s, elbow and wrists 180 deg/s."""
    m10 = scene.build_model(PhysicsConfig(arm="ur10e", mount="hande"), ball=False)
    m5 = scene.build_model(PhysicsConfig(arm="ur5e", mount="hande"), ball=False)
    np.testing.assert_allclose(scene.Arm(m10).flange_pos, [0, 0.11655, 0])
    np.testing.assert_allclose(scene.Arm(m5).flange_pos, [0, 0.100, 0])
    np.testing.assert_allclose(np.degrees(RunConfig.for_arm("ur10e").command.qd_max), [120, 120, 180, 180, 180, 180])
    assert m10.nbody > 0 and scene.Arm(m10).reach_max == 1.30 and scene.Arm(m5).reach_max == 0.85


def test_configs_saved_before_the_gripper_load_as_the_flange_mount():
    d = RunConfig().to_dict()
    del d["physics"]["mount"], d["handle_heading_deg"]
    c = RunConfig.from_dict(json.loads(json.dumps(d)))
    assert c.physics.mount == "flange" and c.handle_heading_deg is None
    assert RunConfig.from_dict(RunConfig().to_dict()).physics.mount == "clamp"
