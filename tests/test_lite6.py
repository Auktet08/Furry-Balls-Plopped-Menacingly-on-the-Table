"""Lite6Backend and lite6_check against the fake XArmAPI (bouncer/robot/fake_xarm.py): start-up order, refusals,
streaming, every way streaming stops, shutdown, the TCP offset, and that the check never changes the arm."""

import math

import numpy as np
import pytest

from bouncer import scene
from bouncer.bounce.config import ControlConfig, PhysicsConfig
from bouncer.bounce.paddle import guard_limits, paddle_tool
from bouncer.config import Lite6Config
from bouncer.geometry import make_pose
from bouncer.robot.fake_xarm import FakeXArmAPI
from bouncer.robot.guard import GuardFlag
from bouncer.robot.lite6 import Lite6Backend, matrix_to_rpy, rpy_to_matrix, tcp_offset_from_model
from bouncer.tools import lite6_check

CFG = ControlConfig()
REST_DEG = [0.0, 10.0, 100.0, 0.0, 80.0, 0.0]      # where the fake arm stands before connect()


@pytest.fixture(scope="module")
def arm():
    return scene.Arm(scene.build_model(PhysicsConfig(), ball=False))


@pytest.fixture(scope="module")
def q_start(arm):
    return scene.start_q(arm.m, CFG.face_nominal, CFG.handle_heading_deg)


def new_backend(arm, q_start, lite6_cfg, factory):
    """A Lite6Backend with the paddle and the bounce task's guard limits, as live.py builds it."""
    return Lite6Backend(lite6_cfg, arm, paddle_tool(arm, lite6_cfg), CFG.guard,
                        guard_limits(CFG.guard, CFG.face_nominal), q_start, xarm_api_factory=factory)


def make(arm, q_start, fake=None, **lite6):
    """(backend, fake): a backend whose factory returns the fake, standing at REST_DEG, no start-up pauses."""
    fake = fake if fake is not None else FakeXArmAPI("10.0.0.1", is_radian=True)
    fake.place(np.radians(REST_DEG))
    backend = new_backend(arm, q_start, Lite6Config(ip="10.0.0.1", **lite6), lambda ip: fake)
    backend._sleep = lambda s: None
    backend._clock = ticking_clock(CFG.dt)            # sends arrive on schedule, however fast the test runs
    return backend, fake


def ticking_clock(step):
    t = [0.0]

    def clock():
        t[0] += step
        return t[0]
    return clock


def index(fake, name, *args):
    """Position of the first call `name` (with these positional args, if given) in the fake's log."""
    for i, (n, a, _) in enumerate(fake.calls):
        if n == name and (not args or a[:len(args)] == args):
            return i
    raise AssertionError(f"{name}{args} never called: {fake.names}")


def park_pose():
    return make_pose(*CFG.face_nominal, 0.0, 0.0, math.radians(CFG.handle_heading_deg))


def assert_stopped_and_disconnected(backend, fake):
    assert backend.api is None
    assert ("set_state", (4,), {}) in fake.calls
    assert fake.names[-1] == "disconnect"


# -- start-up ----------------------------------------------------------------------------------------------------------
def test_startup_order_moves_in_mode_0_and_enters_servo_mode_only_after_the_move_is_verified(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()

    move = index(fake, "set_servo_angle")
    servo = index(fake, "set_mode", 1)
    assert index(fake, "clean_error") < index(fake, "motion_enable") < index(fake, "set_mode", 0) < move
    assert index(fake, "set_tcp_load") < move and index(fake, "set_tcp_offset") < move
    assert [n for n in fake.names[move + 1:servo]] == ["get_servo_angle"]     # the check of the move, then Mode 1
    assert fake.names.count("set_servo_angle") == 1
    assert ("set_state", (0,), {}) == fake.calls[servo + 1]
    assert "set_servo_angle_j" not in fake.names

    # the move: the start pose, slowly, radians, waited for, with a timeout longer than the move
    target, speed, mvacc, timeout = fake.last_move
    np.testing.assert_allclose(target[:6], q_start)
    assert speed == pytest.approx(math.radians(Lite6Config().start_speed_deg_s))
    travel = np.max(np.abs(q_start - np.radians(REST_DEG)))
    assert timeout > travel / speed
    assert fake.calls[move][2]["wait"] is True and fake.calls[move][2]["is_radian"] is True

    # payload and TCP offset as configured
    name, args, kw = fake.calls[index(fake, "set_tcp_load")]
    assert args[0] == Lite6Config().payload_kg and list(args[1]) == Lite6Config().payload_com_mm
    name, args, kw = fake.calls[index(fake, "set_tcp_offset")]
    assert kw["is_radian"] is True
    np.testing.assert_allclose(args[0], tcp_offset_from_model(arm))

    # Mode 1, and the guard seeded where the arm is, at rest
    assert fake.mode == 1 and fake.violations == []
    np.testing.assert_allclose(backend.guard.q_cmd, fake.get_servo_angle(is_radian=True)[1][:6])
    np.testing.assert_array_equal(backend.guard.qd_cmd, np.zeros(6))


def test_no_tcp_offset_when_disabled(arm, q_start):
    backend, fake = make(arm, q_start, set_tcp_offset=False)
    backend.connect()
    assert "set_tcp_offset" not in fake.names and fake.mode == 1


def test_refuses_to_stream_when_the_start_pose_is_missed(arm, q_start):
    backend, fake = make(arm, q_start)
    fake.move_shortfall = np.radians([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])    # stops 1 deg short on joint 3 (tol 0.5)
    with pytest.raises(RuntimeError, match="missed the start pose: joint 3"):
        backend.connect()
    assert ("set_mode", (1,), {}) not in fake.calls
    assert "set_servo_angle_j" not in fake.names
    assert_stopped_and_disconnected(backend, fake)
    with pytest.raises(RuntimeError, match="connect"):
        backend.send_pose_guarded(park_pose(), CFG.dt)


def test_refuses_an_arm_that_reports_an_error_without_clearing_it(arm, q_start):
    backend, fake = make(arm, q_start)
    fake.error = 31
    with pytest.raises(RuntimeError, match="controller error 31"):
        backend.connect()
    assert "clean_error" not in fake.names and "set_servo_angle" not in fake.names
    assert_stopped_and_disconnected(backend, fake)


def test_refuses_an_arm_that_is_not_a_lite6(arm, q_start):
    class XArm6(FakeXArmAPI):
        device_type = property(lambda self: 6)
    backend, fake = make(arm, q_start, fake=XArm6("10.0.0.1", is_radian=True))
    with pytest.raises(RuntimeError, match="not a Lite 6"):
        backend.connect()
    assert "motion_enable" not in fake.names


def test_refuses_an_api_in_degrees(arm, q_start):
    backend, fake = make(arm, q_start, fake=FakeXArmAPI("10.0.0.1", is_radian=False))
    with pytest.raises(RuntimeError, match="is_radian=True"):
        backend.connect()
    assert "set_servo_angle" not in fake.names


def test_refuses_to_stream_when_the_report_thread_is_stale(arm, q_start):
    backend, fake = make(arm, q_start)
    fake.report_angles = np.zeros(7)               # the report never updates
    with pytest.raises(RuntimeError, match="report thread"):
        backend.connect()
    assert "set_servo_angle_j" not in fake.names
    assert_stopped_and_disconnected(backend, fake)


def test_an_unreachable_arm_is_a_clear_error(arm, q_start):
    def unreachable(ip):
        raise Exception("connect socket failed")       # what the SDK's constructor raises
    backend = new_backend(arm, q_start, Lite6Config(ip="10.9.9.9"), unreachable)
    with pytest.raises(RuntimeError, match="could not connect to the arm at 10.9.9.9"):
        backend.connect()
    assert backend.api is None


def test_ctrl_c_during_the_start_move_stops_the_arm(arm, q_start):
    backend, fake = make(arm, q_start)
    fake.raises["set_servo_angle"] = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        backend.connect()
    assert_stopped_and_disconnected(backend, fake)


# -- streaming ---------------------------------------------------------------------------------------------------------
def test_streaming_sends_the_guarded_targets_and_reports_angles_in_radians(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    dt = CFG.dt
    poses = [park_pose()] * 20 + [park_pose().with_position(np.add(CFG.face_nominal, [0, 0, 0.0005 * k]))
                                  for k in range(100)]
    for pose in poses:
        fb = backend.send_pose_guarded(pose, dt)
        name, args, kw = fake.calls[-1]
        assert name == "set_servo_angle_j" and kw["is_radian"] is True
        np.testing.assert_allclose(args[0], fb.q_cmd)                    # what was streamed is the guard's target
        np.testing.assert_allclose(fb.q_cmd, backend.guard.q_cmd)
        np.testing.assert_allclose(fb.q_actual, fake.angles[:6])         # the report's angles ...
        assert fb.q_actual.shape == (6,) and fb.backend_code == 0
    np.testing.assert_allclose(fb.q_actual[2], q_start[2], atol=0.2)    # ... in radians (joint 3 ~ 4.5, not 260)
    p, _ = arm.fk(fb.q_cmd)
    assert p[2] > CFG.face_nominal[2] + 0.01                             # the face went up as asked
    assert fake.violations == []                                         # Mode 1 only, no jumps


def test_a_pose_far_outside_the_box_is_clamped_not_jumped_to(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    far = park_pose().with_position(np.add(CFG.face_nominal, [0.5, 0.5, 0.5]))
    for _ in range(50):
        fb = backend.send_pose_guarded(far, CFG.dt)
    assert fb.guard_flags & GuardFlag.CLAMPED_TO_BOX
    assert fake.violations == []


def test_ticks_bunched_up_by_a_stall_are_throttled_to_real_time(arm, q_start):
    on_time, fake_a = make(arm, q_start)
    bunched, fake_b = make(arm, q_start)
    bunched._clock = ticking_clock(CFG.dt / 10)       # a catch-up burst: ticks 0.4 ms apart
    up = park_pose().with_position(np.add(CFG.face_nominal, [0, 0, 0.08]))
    for backend in (on_time, bunched):
        backend.connect()
        q0 = backend.guard.q_cmd.copy()
        for _ in range(25):
            backend.send_pose_guarded(up, CFG.dt)
        backend.travel = np.max(np.abs(backend.guard.q_cmd - q0))
    assert bunched.travel < on_time.travel / 20       # acceleration-limited: travel ~ t^2, a tenth of the time
    assert fake_b.violations == []


def test_joint_speed_stays_within_its_limit_in_real_time_when_ticks_jitter(arm, q_start):
    """Sends alternately 1.25 and 0.75 dt apart (each on-time tick after a late one comes early): the joint speed
    measured over the real spacing never exceeds qd_max. (Guarded with dt, the early tick's step would come out at
    4/3 of it. The speed does ripple, 0.8-1.0 of the limit, since a late tick may not take a longer step.)"""
    backend, fake = make(arm, q_start)
    backend.connect()
    steps = [1.25 * CFG.dt, 0.75 * CFG.dt]
    t = [0.0]

    def jittery_clock():
        t[0] += steps[len(times) % 2]
        return t[0]
    backend._clock = jittery_clock
    times, qs = [], []
    far = park_pose().with_position(np.add(CFG.face_nominal, [0, 0, -0.12]))   # a long move: speed-limited
    for _ in range(200):
        backend.send_pose_guarded(far, CFG.dt)
        times.append(t[0])
        qs.append(backend.guard.q_cmd.copy())
    spacing = np.diff(times)
    speed = np.diff(np.array(qs), axis=0) / spacing[:, None]
    assert np.max(np.abs(speed) / np.asarray(CFG.guard.qd_max)) <= 1 + 1e-9
    assert np.max(np.abs(speed)) > 0.9 * min(CFG.guard.qd_max)                # the move reached the limit


def test_repeated_sdk_error_codes_stop_the_arm(arm, q_start):
    backend, fake = make(arm, q_start, max_consecutive_errors=5)
    backend.connect()
    fake.codes["set_servo_angle_j"] = [9, 9, 0, 9, 9, 9, 9]       # a good reply resets the count: no stop yet
    for code in [9, 9, 0, 9, 9, 9, 9]:
        assert backend.send_pose_guarded(park_pose(), CFG.dt).backend_code == code
    fake.codes["set_servo_angle_j"] = [9]
    with pytest.raises(RuntimeError, match="5 non-zero SDK codes in a row"):
        backend.send_pose_guarded(park_pose(), CFG.dt)
    assert_stopped_and_disconnected(backend, fake)


def test_a_controller_error_stops_the_arm(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    backend.send_pose_guarded(park_pose(), CFG.dt)
    fake.error = 22
    with pytest.raises(RuntimeError, match="controller error 22"):
        backend.send_pose_guarded(park_pose(), CFG.dt)
    assert_stopped_and_disconnected(backend, fake)


def test_a_stopped_arm_stops_the_run(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    fake._state = 4                                   # someone pressed stop (the report shows state 4)
    with pytest.raises(RuntimeError, match="state 4"):
        backend.send_pose_guarded(park_pose(), CFG.dt)
    assert backend.api is None


def test_an_arm_that_does_not_follow_stops_the_run(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    fake.report_angles = np.concatenate([q_start + math.radians(30.0), [0.0]])
    with pytest.raises(RuntimeError, match="not following"):
        backend.send_pose_guarded(park_pose(), CFG.dt)
    assert backend.api is None


# -- shutdown ----------------------------------------------------------------------------------------------------------
def test_shutdown_before_connect_does_nothing(arm, q_start):
    built = []
    backend = new_backend(arm, q_start, Lite6Config(), lambda ip: built.append(ip))
    backend.shutdown()
    backend.shutdown()
    assert built == []


def test_shutdown_is_idempotent(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    backend.shutdown()
    backend.shutdown()
    assert fake.names.count("disconnect") == 1
    assert fake.calls.count(("set_state", (4,), {})) == 1
    assert fake.state == 4 and not fake.connected


def test_a_second_ctrl_c_during_the_stop_still_stops_the_arm(arm, q_start):
    """Ctrl+C pressed again while set_state(4) waits for its reply: the stop is retried, not abandoned with the arm
    enabled, and nothing escapes to skip the caller's clean-up (the cycle log's flush)."""
    backend, fake = make(arm, q_start)
    backend.connect()
    real_set_state, presses = fake.set_state, [1]

    def set_state(state=0):
        if state == 4 and presses:
            presses.pop()
            raise KeyboardInterrupt
        return real_set_state(state)
    fake.set_state = set_state
    backend.shutdown()
    assert fake.state == 4 and "disconnect" in fake.names and backend.api is None


def test_shutdown_never_raises_when_the_connection_is_gone(arm, q_start):
    backend, fake = make(arm, q_start)
    backend.connect()
    fake.raises["set_state"] = ConnectionResetError("gone")
    fake.raises["disconnect"] = OSError("gone")
    backend.shutdown()
    assert backend.api is None

    backend, fake = make(arm, q_start)
    backend.connect()
    fake.codes["set_state"] = [-1, -1, -1]           # NOT_CONNECTED every time: retried, logged, no exception
    backend.shutdown()
    assert fake.calls.count(("set_state", (4,), {})) == 3 and backend.api is None


# -- the TCP offset ----------------------------------------------------------------------------------------------------
def test_tcp_offset_puts_the_face_beside_the_wrist_past_the_flange(arm, q_start):
    off = tcp_offset_from_model(arm)
    assert off[2] == pytest.approx(1000 * scene.LAYOUT["face_z"], abs=1e-6)      # 77.5 mm along flange z
    assert off[0] == pytest.approx(1000 * scene.LAYOUT["face_x"], abs=1e-6)      # the rubber, 55.6 mm out
    assert off[1] == pytest.approx(0.0, abs=1e-6)
    R = rpy_to_matrix(*off[3:])
    np.testing.assert_allclose(R[:, 0], [0, 0, 1], atol=1e-9)    # TCP x (handle) along the tool axis
    np.testing.assert_allclose(R[:, 2], [1, 0, 0], atol=1e-9)    # TCP z (face normal) across it
    # flange pose composed with the offset is the model's face, at any joint angles
    for q in (q_start, np.radians(REST_DEG)):
        p_f, R_f = arm.flange_pose(q)
        p, Rf = arm.fk(q)
        np.testing.assert_allclose(p_f + R_f @ np.array(off[:3]) / 1000, p, atol=1e-9)
        np.testing.assert_allclose(R_f @ R, Rf, atol=1e-9)


def test_rpy_round_trip_including_the_gimbal_lock():
    rng = np.random.default_rng(3)
    for r, p, y in [rng.uniform([-3, -1.5, -3], [3, 1.5, 3]) for _ in range(200)] + [(1.0, math.pi / 2, 0.3),
                                                                                     (-2.0, -math.pi / 2, 0.7)]:
        R = rpy_to_matrix(r, p, y)
        np.testing.assert_allclose(rpy_to_matrix(*matrix_to_rpy(R)), R, atol=1e-9)


# -- lite6_check -------------------------------------------------------------------------------------------------------
READ_ONLY = {"get_err_warn_code", "get_servo_angle", "get_position", "get_position_aa", "get_forward_kinematics"}


def quiet(*a):
    pass


@pytest.mark.parametrize("tcp", ["flange", "face"])
def test_check_passes_on_a_matching_arm_and_never_changes_it(arm, q_start, tcp):
    fake = lite6_check.make_fake_arm(arm, np.radians(lite6_check.FAKE_POSE_DEG), tcp)
    before = (fake.mode, fake.state, fake.tcp_offset, fake.tcp_load, list(fake.angles))
    result = lite6_check.run_check(fake, arm, q_start, out=quiet)
    assert result["pass"], result["reasons"]
    assert result["tcp_offset_kind"] == tcp
    assert set(fake.names) <= READ_ONLY
    assert (fake.mode, fake.state, fake.tcp_offset, fake.tcp_load, list(fake.angles)) == before


def test_check_finds_a_joint_zero_error_and_names_it(arm, q_start):
    fake = lite6_check.make_fake_arm(arm, np.radians(lite6_check.FAKE_POSE_DEG), "flange", [0, 0, 0, 4.0, 0, 0])
    result = lite6_check.run_check(fake, arm, q_start, out=quiet)
    assert not result["pass"]
    assert any("J4 +4.0 deg" in n for n in result["notes"])


def test_check_detects_the_other_rpy_convention(arm, q_start):
    fake = FakeXArmAPI("fake", is_radian=True, kinematics=arm, rpy_convention="xyz")
    fake.place(np.radians(lite6_check.FAKE_POSE_DEG))
    result = lite6_check.run_check(fake, arm, q_start, out=quiet)
    assert not result["pass"]
    assert any("Rx.Ry.Rz" in r for r in result["reasons"])


def test_check_cli_fake_run(capsys):
    assert lite6_check.main(["--fake"]) == 0
    assert "VERDICT: PASS" in capsys.readouterr().out
    assert lite6_check.main(["--fake", "--fake-joint-error-deg", "0", "8", "0", "0", "0", "0"]) == 1


def test_start_path_check_flags_a_paddle_driven_into_the_frame(arm, q_start):
    """At all-zero joints the flange points down 0.15 m above the base: the mounted paddle would be in the frame."""
    clearance, what, where = lite6_check.start_path_clearance(arm, np.zeros(6), q_start)
    assert clearance < 0 and where == 0.0 and what.startswith("paddle")
    clearance, _, _ = lite6_check.start_path_clearance(arm, np.radians([0.0, 0.0, 90.0, 0.0, 90.0, 0.0]), q_start)
    assert clearance > 0.05
