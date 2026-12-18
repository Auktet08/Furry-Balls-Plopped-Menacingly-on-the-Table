"""The pick-and-place scene (bouncer/pickplace/scene.py): it builds, and its two frames agree with each other; and the
verdict of `bouncer pick-demo --check`. No simulation here: the check itself plans and runs the pick (CI runs it when
the code it depends on changes). These tests check the code against itself, not against the real cell, which is
unverified (docs/measurements-to-verify.md)."""

import mujoco
import numpy as np

from bouncer.pickplace import demo, scene


def test_the_scene_builds_with_the_arm_gripper_can_and_marks():
    m = scene.build()
    assert [m.actuator(i).name for i in range(m.nu)] == [f"joint{i}" for i in range(1, 7)] + ["gripper"]
    for name in ("gripper/tcp", "place"):
        assert m.site(name).id >= 0
    assert m.body("can").id >= 0 and m.key("home").id >= 0


def test_the_cell_body_turns_cell_coordinates_the_way_cell_to_world_does():
    m = scene.build()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    R = d.body("cell").xmat.reshape(3, 3)
    p = np.array([0.3, 0.2, -0.1])
    np.testing.assert_allclose(R @ p + d.body("cell").xpos, scene.cell_to_world(*p), atol=1e-12)
    np.testing.assert_allclose(scene.cell_to_world(0, 1, 0), [1, 0, 0])   # cell +y (into the case) = world +x


def test_the_check_passes_a_can_on_its_mark_and_nothing_else_touched():
    assert demo.check_failures(0.8, -0.1, 0.0, {}) == []


def test_the_check_fails_a_can_off_its_mark_tipped_over_or_any_stray_contact():
    assert len(demo.check_failures(demo.CHECK_OFF_MM + 0.1, 0, 0, {})) == 1
    assert len(demo.check_failures(0, -demo.CHECK_HEIGHT_MM - 0.1, 0, {})) == 1
    assert len(demo.check_failures(0, 0, demo.CHECK_TILT_DEG + 0.1, {})) == 1
    assert len(demo.check_failures(0, 0, 0, {("carry", "can", "case_wall"): 0.002})) == 1
    assert len(demo.check_failures(float("nan"), float("nan"), float("nan"), {})) == 3   # a lost can is a failure
