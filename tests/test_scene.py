"""The Lite 6 MuJoCo model: the paddle's working pose, IK, the envelope margins and the payload."""

import math

import mujoco
import numpy as np
import pytest

from bouncer import scene
from bouncer.bounce.config import ControlConfig, PhysicsConfig
from bouncer.config import Lite6Config

CTRL = ControlConfig()
FACE = CTRL.face_nominal
HEADING = CTRL.handle_heading_deg


@pytest.fixture(scope="module")
def arm():
    return scene.Arm(scene.build_model(PhysicsConfig()))


@pytest.fixture(scope="module")
def working_q(arm):
    return scene.best_ik(arm, FACE, heading_deg=HEADING)


def test_working_pose_is_face_up_at_the_configured_point(arm, working_q):
    p, R = arm.fk(working_q)
    assert np.linalg.norm(p - FACE) < 1e-4
    assert math.degrees(math.acos(min(1.0, R[2, 2]))) < 0.1
    np.testing.assert_allclose(R[:, 0], scene.heading_vec(HEADING), atol=1e-4)    # handle points the set way


def test_paddle_sits_beside_the_wrist_with_its_blade_past_the_flange(arm, working_q):
    """The face normal is across the tool axis and points away from it; the face centre sits half a blade past the
    flange face, off the axis by the wrist's radius, half the handle and half the blade."""
    p, R = arm.fk(working_q)
    flange, R_flange = arm.flange_pose(working_q)
    offset = R_flange.T @ (p - flange)
    assert abs(R[:, 2] @ R_flange[:, 2]) < 1e-6
    np.testing.assert_allclose(R_flange.T @ R[:, 2], [1, 0, 0], atol=1e-6)       # out of the face = flange +x
    np.testing.assert_allclose(offset, [scene.LAYOUT["face_x"], 0, scene.LAYOUT["face_z"]], atol=1e-6)
    assert scene.LAYOUT["face_x"] > scene.MOUNT["wrist_r"] + scene.PADDLE["handle_t"] / 2


def test_arm_payload_default_is_the_model_paddle():
    cfg = Lite6Config()
    assert cfg.payload_kg == pytest.approx(scene.PAYLOAD["mass"])
    np.testing.assert_allclose(cfg.payload_com_mm, np.array(scene.PAYLOAD["com"]) * 1000, atol=0.05)


def test_working_pose_keeps_every_margin_over_the_stroke_range(arm, working_q):
    q0, worst = scene.pose_margins(arm, FACE, HEADING, q0=working_q)
    assert q0 is not None
    assert set(worst) == {"elbow", "wrist", "limits", "reach", "inner", "column"}
    assert all(v > 0 for v in worst.values()), worst


def test_column_clearance_goes_negative_inside_the_arm(arm, working_q):
    arm.envelope(working_q)
    assert arm.column_clearance() > 0.01         # ~21 mm: the wrist is only 77.5 mm from the face centre
    wrist = arm.d.xpos[arm.wrist_centre].copy()
    assert arm.column_clearance(centre=wrist) < 0


def test_ik_round_trip_on_random_targets_in_the_stroke_range(arm, working_q):
    rng = np.random.default_rng(1)
    face = np.array(FACE)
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


def test_envelope_flags_the_wrist_near_its_singularity_and_its_limit(arm, working_q):
    for deg in (10.0, -118.0):
        q = working_q.copy()
        q[4] = math.radians(deg)
        assert arm.envelope(q)["wrist"] < 0
    q = working_q.copy()
    q[1] = math.radians(155)                                             # joint2 limit is +/-150 deg
    assert arm.envelope(q)["limits"] < 0


def test_wrap_keeps_the_elbow_inside_its_range(arm):
    q = arm.wrap([0, 0, math.radians(250), 0, 0, 0])
    assert q[2] == pytest.approx(math.radians(250))


def test_envelope_flags_target_inside_the_inner_cylinder(arm):
    q = scene.best_ik(arm, [0.0, 0.10, 0.45])
    assert q is not None
    assert arm.envelope(q)["inner"] < 0


def test_envelope_monitor_reports_a_violation(arm, working_q):
    mon = scene.EnvelopeMonitor(arm, 0.002)
    q = working_q.copy()
    q[2] = math.radians(295)
    mon.update(q, np.zeros(6), every=1)
    assert mon.summary()["violation"]


def test_start_q_matches_best_ik_and_is_cached(arm, working_q):
    m = scene.model_for(PhysicsConfig())
    q1 = scene.start_q(m, FACE, HEADING)
    q1[0] += 1.0                                                          # a caller's copy, not the cache
    q2 = scene.start_q(m, FACE, HEADING)
    np.testing.assert_allclose(arm.fk(q2)[0], FACE, atol=1e-6)
    assert not np.allclose(q1, q2)


def test_model_with_ball_compiles_and_ball_starts_at_rest():
    m = scene.build_model(PhysicsConfig())
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    j = m.body("ball").jntadr[0]
    np.testing.assert_allclose(d.qpos[m.jnt_qposadr[j]:m.jnt_qposadr[j] + 3], [0, 0.5, 0.6])
    np.testing.assert_allclose(d.qvel[m.jnt_dofadr[j]:m.jnt_dofadr[j] + 6], 0)


def test_joint_ranges_and_payload_are_the_lite6_datasheet_values(arm):
    np.testing.assert_allclose(np.degrees(arm.qrange[[1, 2, 4]]), [[-150, 150], [-3.5, 300], [-124, 124]],
                               atol=0.01)
    assert scene.PAYLOAD["mass"] < 0.6                                    # Lite 6 rated payload 600 g
