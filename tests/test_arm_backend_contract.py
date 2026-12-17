"""The ArmBackend contract (bouncer/robot/backend.py), run against every backend: the simulated arm and the Lite 6
backend on the fake SDK. A task may count on what is tested here whichever backend it is given."""

import math

import numpy as np
import pytest

from bouncer import scene
from bouncer.bounce.config import ArmResponseConfig, ControlConfig, PhysicsConfig
from bouncer.bounce.paddle import guard_limits, paddle_tool
from bouncer.bounce.sim.backend import MuJoCoSimBackend
from bouncer.config import Lite6Config
from bouncer.geometry import PaddlePose, Pose
from bouncer.robot.fake_xarm import FakeXArmAPI
from bouncer.robot.guard import GuardFlag
from bouncer.robot.lite6 import Lite6Backend

CFG = ControlConfig()
DT = CFG.dt
YAW = math.radians(CFG.handle_heading_deg)
STEP_SLACK = 1e-9                     # rad: floating-point room on the joint speed bound


@pytest.fixture(scope="module")
def arm():
    return scene.Arm(scene.build_model(PhysicsConfig(), ball=False))


@pytest.fixture(scope="module")
def q_start(arm):
    return scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)


def sim_backend(arm, q_start):
    return MuJoCoSimBackend(CFG, ArmResponseConfig(), arm, q_start, np.random.default_rng(0))


def lite6_backend(arm, q_start):
    """Connected to a fake arm already standing at q_start, the start-up pauses skipped, sends on schedule."""
    fake = FakeXArmAPI("10.0.0.1", is_radian=True)
    fake.place(q_start)
    cfg = Lite6Config(ip="10.0.0.1")
    backend = Lite6Backend(cfg, arm, paddle_tool(arm, cfg), CFG.guard, guard_limits(CFG.guard, CFG.face_nominal),
                           q_start, xarm_api_factory=lambda ip: fake)
    backend._sleep = lambda s: None
    t = [0.0]

    def clock():
        t[0] += DT
        return t[0]
    backend._clock = clock
    backend.connect()
    return backend


BACKENDS = {"sim": sim_backend, "lite6-fake": lite6_backend}


@pytest.fixture(params=list(BACKENDS))
def make(request, arm, q_start):
    return lambda: BACKENDS[request.param](arm, q_start)


def park(dz=0.0, roll=0.0):
    x, y, z = CFG.face_nominal
    return PaddlePose(x, y, z + dz, roll, 0.0, YAW)


def run(backend, poses, send="send_tcp_pose"):
    return [getattr(backend, send)(pose, DT) for pose in poses]


def test_holding_the_start_pose_streams_the_start_angles(make, q_start):
    backend = make()
    for fb in run(backend, [park().to_pose()] * 10):
        assert fb.guard_flags == GuardFlag.OK and fb.backend_code == 0
        np.testing.assert_allclose(fb.q_cmd, q_start, atol=1e-6)
        assert fb.q_actual is not None and fb.q_actual.shape == (6,)
    np.testing.assert_allclose(fb.q_actual, q_start, atol=1e-6)


def test_a_tcp_pose_moves_the_tcp_there(make, arm):
    backend = make()
    target = park(dz=0.03).to_pose()
    fb = run(backend, [target] * 300)[-1]
    p, R = arm.fk(fb.q_cmd)
    np.testing.assert_allclose(p, target.position, atol=1e-4)
    np.testing.assert_allclose(R[:, 2], target.tool_axis, atol=1e-4)
    np.testing.assert_allclose(R[:, 0], target.heading, atol=1e-4)


def test_send_pose_guarded_is_send_tcp_pose_for_the_same_paddle_pose(make):
    paddle_way, pose_way = make(), make()
    poses = [park(dz=0.0005 * k, roll=0.002 * k) for k in range(40)]
    for a, b in zip(run(paddle_way, poses, "send_pose_guarded"), run(pose_way, [p.to_pose() for p in poses])):
        np.testing.assert_allclose(b.q_cmd, a.q_cmd, atol=1e-9)
        assert a.guard_flags == b.guard_flags


def test_every_step_stays_within_the_joint_speed_limit(make, q_start):
    backend = make()
    q_prev = np.array(q_start)
    for fb in run(backend, [park(dz=0.08).to_pose()] * 200):
        assert np.all(np.abs(fb.q_cmd - q_prev) <= np.asarray(CFG.guard.qd_max) * DT + STEP_SLACK)
        q_prev = fb.q_cmd


def test_a_pose_outside_the_limits_is_clamped_and_flagged(make):
    backend = make()
    far = park(dz=0.5).to_pose()
    assert run(backend, [far])[-1].guard_flags & GuardFlag.CLAMPED_TO_BOX
    tipped = Pose.from_axes(far.position - [0, 0, 0.5], [math.sin(0.5), 0, math.cos(0.5)], [1, 0, 0])
    assert run(backend, [tipped])[-1].guard_flags & GuardFlag.CLAMPED_TILT


def test_shutdown_twice_is_safe(make):
    backend = make()
    run(backend, [park().to_pose()])
    backend.shutdown()
    backend.shutdown()
