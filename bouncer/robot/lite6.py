"""The real UFACTORY Lite 6 behind the ArmBackend interface (bouncer/robot/backend.py), through UFACTORY's xArm Python
SDK (pip install xarm-python-sdk) in Mode 1: online joint streaming with set_servo_angle_j.

    pose -> PoseGuard (same as the simulated arm) -> joint target -> set_servo_angle_j

Run bouncer/tools/lite6_check.py first (read-only): it compares this model's kinematics with the controller's on the
arm.

Start-up, in order (connect()); any failure stops the arm (state 4), disconnects and raises:
  1. connect; refuse anything that is not a Lite 6, or an arm that already reports a controller error (a person
     should see why before it is cleared); then clear errors and warnings, enable motion, Mode 0, state 0
  2. set the tool's payload, and the TCP offset to the tool's TCP (so the arm's own TCP report is the paddle face
     centre, for the bounce task's paddle), then state 0 again and a 0.5 s pause, as UFACTORY's own Blockly code does
     after set_tcp_offset
  3. Mode 0 (position): move slowly to the start joint pose and wait. Mode 1 executes each streamed target directly
     (no planning), so the first streamed target must be where the arm already is; anywhere else would be a jump
  4. check every joint reached the start pose (else raise, still in Mode 0), then Mode 1 (servo), state 0, the
     0.1 s pause UFACTORY's servo_j example uses, and wait for the report to show Mode 1
  5. seed the guard with the arm's actual angles (a blocking read) and zero joint speed, after checking the
     report thread's angles agree with that read (they are the per-tick feedback)

Every tick (send_tcp_pose; send_pose_guarded is the bounce task's adapter onto it): guard, stream, read the latest
joint angles from the SDK's report thread (arm.angles; a blocking get_servo_angle call each tick would add a second
network round trip). The run stops (shutdown, then RuntimeError) on max_consecutive_errors non-zero SDK codes in a
row, a non-zero controller error code, the arm paused or stopped (state 3-5), or a streamed target more than
TRACKING_LIMIT_DEG from the reported angles. A tick that comes sooner
than dt after the previous one (any tick after a late one) is guarded with its real spacing, not dt
(send_tcp_pose), so the joint limits hold in real time.

The report socket: the SDK's default ('rich', port 30002) reports at 5 Hz, so arm.angles would be up to 200 ms old.
We open the real-time report ('real', port 30003, 100 Hz; xarm_ros's README calls it 'dev' and gives the rates). It
carries joint angles, TCP pose, mode and state, but not the error code: with it the SDK's error_code property is
refreshed only by blocking calls. Per tick, controller errors show up instead in set_servo_angle_j's return code
(every reply carries the controller's error flag: code 1 = error, 9 = not ready) and in the state.

shutdown(): state 4 (stop) and disconnect; the control loop calls it from its `finally`, so Ctrl+C or an exception
always stops the arm. Idempotent, safe before connect(), never raises (it logs).

Joints: model joints 1-6 are the SDK's angles[0:6] (the SDK pads to 7). The Menagerie model comes from UFACTORY's
xarm_ros2 URDF, and its joint ranges equal the SDK's own Lite 6 limits table (J2 +/-150, J3 -3.5..300, J5 +/-124 deg),
so the zero angles and directions should match; bouncer/tools/lite6_check.py verifies that on the arm without moving it.

TCP orientation convention (ASSUMED, not settled by the SDK source or docs, which only say "roll: rotate around the
X axis, pitch: ... Y, yaw: ... Z"): R = Rz(yaw) Ry(pitch) Rx(roll), i.e. fixed-axis X then Y then Z, the URDF/ROS
RPY convention. bouncer/tools/lite6_check.py tests it on the arm by reading the same TCP pose as RPY (get_position) and
as axis-angle (get_position_aa, convention-free). A wrong convention only makes the arm's reported TCP orientation
wrong: joint streaming never uses it, and the offset's translation is in the flange frame either way.
"""

import logging
import math
import time

import numpy as np

from bouncer.robot.backend import ArmFeedback
from bouncer.robot.guard import PoseGuard

log = logging.getLogger(__name__)

REPORT_TYPE = "real"              # SDK report socket: 'real' = port 30003 at 100 Hz (see the module docstring)
LITE6_AXIS, LITE6_DEVICE_TYPE = 6, 9   # what the SDK's version string says for a Lite 6 (x3/base.py is_lite6)
START_ACC_DEG_S2 = 100.0          # joint acceleration of the slow start move (the SDK's default is 500 deg/s^2)
START_TIMEOUT_SLACK_S = 10.0      # the start move may take this much longer than travel / speed before it fails
SETTLE_AFTER_TCP_S = 0.5          # pause after set_tcp_offset + set_state(0) (UFACTORY's Blockly code generator)
SETTLE_AFTER_MODE_S = 0.1         # pause after set_mode(1) + set_state(0) (UFACTORY's 7001-servo_j.py example)
WAIT_POLL_S = 0.05                # polling period while waiting for the report thread
MODE_WAIT_S = 1.0                 # wait this long for the report to show the new mode
REPORT_WAIT_S = 1.0               # ... and for the report's joint angles to agree with a blocking read
REPORT_AGREE_DEG = 0.5            # how well they must agree at start-up (the arm is standing still)
TRACKING_LIMIT_DEG = 20.0         # a streamed target this far from the reported angles stops the run. Normal
                                  # tracking error is the arm's lag at full joint speed: 40 ms x 180 deg/s = 7 deg
PAUSED_OR_STOPPED = (3, 4, 5)     # controller states: 3 paused; 4 stopped; 5 also "not ready" in the SDK
STOP_TRIES = 3                    # set_state(4) attempts at shutdown
MIN_SPACING_S = 1e-4              # a tick sooner than dt after the last is guarded with its real spacing, at least
                                  # this, s


def default_xarm_api(ip):
    """The real SDK object, connected (its constructor connects), angles in radians, real-time report."""
    from xarm.wrapper import XArmAPI  # imported here so the simulator and the tests never need the SDK
    return XArmAPI(ip, is_radian=True, report_type=REPORT_TYPE)


class Lite6Backend:
    def __init__(self, arm_cfg, arm, tool, guard_cfg, limits, q_start, xarm_api_factory=None):
        """arm_cfg: Lite6Config (IP, whether to set the TCP offset, start speed, error limit); arm: scene.Arm
        (kinematics of the arm with its tool, for the guard); tool: Tool (TCP offset and payload); guard_cfg:
        GuardConfig; limits: GuardLimits, the task's; q_start: the start joint pose, rad; xarm_api_factory:
        callable(ip) -> XArmAPI (tests pass a fake; default: default_xarm_api, the real SDK)."""
        self.cfg = arm_cfg
        self.tool = tool
        self.guard = PoseGuard(guard_cfg, arm, limits, q_start)
        self.q_start = np.array(q_start, float)
        self._factory = xarm_api_factory if xarm_api_factory is not None else default_xarm_api
        self._sleep = time.sleep          # tests replace it: the start-up pauses are for the real controller
        self._clock = time.perf_counter   # ... and this (the burst throttle in send_tcp_pose)
        self._t_last_send = None
        self._consecutive_errors = 0
        self.q_actual = None              # the arm's latest reported joint angles, rad (as MuJoCoSimBackend.q_actual)
        self.api = None

    # -- start-up ---------------------------------------------------------------------------------------------------
    def connect(self):
        """Steps 1-5 of the module docstring. Raises (after stopping the arm and disconnecting) if the arm is not a
        Lite 6, reports an error, refuses a command, or misses the start pose."""
        if self.api is not None:
            raise RuntimeError("Lite6Backend.connect: already connected")
        _say(f"connecting to {self.cfg.ip}")
        try:
            self.api = self._factory(self.cfg.ip)
        except Exception as e:            # the SDK raises a bare Exception("connect socket failed")
            raise RuntimeError(f"could not connect to the arm at {self.cfg.ip}: {e}") from e
        try:
            self._start_up()
        except BaseException:             # Ctrl+C during the slow start move must stop the arm too
            self.shutdown()
            raise

    def _start_up(self):
        api = self.api

        # 1. Connected, a Lite 6, no error; then clear, enable, Mode 0, state 0.
        api.connect()                     # a no-op if the constructor already connected (x3/base.py connect)
        if not api.connected:
            raise RuntimeError(f"could not connect to the arm at {self.cfg.ip}")
        if not api.default_is_radian:
            raise RuntimeError("the XArmAPI must be created with is_radian=True (arm.angles is read as radians)")
        if (api.axis, api.device_type) != (LITE6_AXIS, LITE6_DEVICE_TYPE):
            raise RuntimeError(f"not a Lite 6: the SDK reports axis {api.axis}, device type {api.device_type} "
                               f"(a Lite 6 is {LITE6_AXIS}, {LITE6_DEVICE_TYPE})")
        _say(f"firmware {api.version}")
        error, warn = self._error_warn()
        if error:
            raise RuntimeError(f"the arm reports controller error {error}: find its cause and clear it (UFACTORY "
                               f"Studio) before starting; this backend does not clear errors it did not see happen")
        if warn:
            _say(f"controller warning {warn}: clearing it")
        self._check(api.clean_error(), "clean_error")
        self._check(api.clean_warn(), "clean_warn")
        self._check(api.motion_enable(enable=True), "motion_enable(True)")
        self._check(api.set_mode(0), "set_mode(0)")
        self._check(api.set_state(0), "set_state(0)")

        # 2. Payload and TCP offset (both only last until the controller reboots: we never call save_conf).
        tool = self.tool
        self._check(api.set_tcp_load(tool.payload_kg, list(tool.payload_com_mm)), "set_tcp_load")
        _say(f"{tool.name}: payload {tool.payload_kg} kg at {list(tool.payload_com_mm)} mm (flange frame)")
        if self.cfg.set_tcp_offset:
            offset = list(tool.tcp_offset)
            self._check(api.set_tcp_offset(offset, is_radian=True, wait=True), "set_tcp_offset")
            _say(f"TCP offset to the {tool.name}'s TCP: " + _fmt_offset(offset))
        self._check(api.set_state(0), "set_state(0)")
        self._sleep(SETTLE_AFTER_TCP_S)
        error, _ = self._error_warn()
        if error:
            raise RuntimeError(f"controller error {error} after setting the payload and TCP offset")

        # 3. Slow Mode 0 move to the start pose.
        q_now = self._read_angles()
        speed = math.radians(self.cfg.start_speed_deg_s)
        travel = float(np.max(np.abs(self.q_start - q_now)))
        t_move = travel / speed
        _say(f"moving to the start pose at {self.cfg.start_speed_deg_s:.0f} deg/s, ~{t_move:.0f} s\n"
             f"    from {_fmt_deg(q_now)}\n    to   {_fmt_deg(self.q_start)}")
        code = api.set_servo_angle(angle=self.q_start.tolist(), speed=speed, mvacc=math.radians(START_ACC_DEG_S2),
                                   is_radian=True, wait=True, timeout=t_move + START_TIMEOUT_SLACK_S)
        self._check(code, "the start move (set_servo_angle, wait=True)")

        # 4. Reached it? Only then Mode 1.
        q_now = self._read_angles()
        miss_deg = np.degrees(np.abs(q_now - self.q_start))
        if np.any(miss_deg > self.cfg.start_tolerance_deg):
            j = int(np.argmax(miss_deg))
            raise RuntimeError(f"missed the start pose: joint {j + 1} is {miss_deg[j]:.2f} deg off (tolerance "
                               f"{self.cfg.start_tolerance_deg} deg); not switching to servo mode. "
                               f"Actual {_fmt_deg(q_now)}")
        self._check(api.set_mode(1), "set_mode(1)")
        self._check(api.set_state(0), "set_state(0)")
        self._sleep(SETTLE_AFTER_MODE_S)
        if not self._wait_for(lambda: api.mode == 1, MODE_WAIT_S):
            raise RuntimeError(f"the arm did not enter Mode 1 (servo): it reports mode {api.mode}")
        if api.state in PAUSED_OR_STOPPED:
            raise RuntimeError(f"the arm is paused or stopped (state {api.state}) after entering Mode 1")

        # 5. Seed the guard with where the arm actually is, once the report thread agrees.
        q_actual = self._read_angles()
        agree = lambda: np.max(np.abs(self._latest_angles() - q_actual)) < math.radians(REPORT_AGREE_DEG)
        if not self._wait_for(agree, REPORT_WAIT_S):
            raise RuntimeError("the SDK's report thread is not delivering joint angles that match a direct read "
                               f"(report {_fmt_deg(self._latest_angles())} vs read {_fmt_deg(q_actual)}): "
                               f"is report port 30003 reachable?")
        self.guard.hold_at(q_actual)
        self.q_actual = q_actual
        self._consecutive_errors = 0
        self._t_last_send = None
        _say("Mode 1 (servo): streaming from the arm's actual angles")

    # -- every tick -------------------------------------------------------------------------------------------------
    def send_pose_guarded(self, pose, dt):
        """The bounce task's PaddlePose has the members the guard reads (bouncer/geometry.py): send_tcp_pose."""
        return self.send_tcp_pose(pose, dt)

    def send_tcp_pose(self, pose, dt):
        """Guard the pose, stream the joint target, report back. The only network wait is set_servo_angle_j's
        reply (one LAN round trip; the SDK waits for every command's reply, up to its 2 s timeout); the rest are
        plain attribute reads the report thread fills. Stops the arm and raises RuntimeError on the failures listed
        in the module docstring.

        Real-time limits: a tick that comes sooner than dt after the previous one (the on-time tick after a late
        one, or a loop catching up after a stall) is guarded with the wall-clock time since then instead of dt, so
        the guard's joint speed and acceleration limits hold in real time, not just per tick. A late tick keeps dt:
        it may not take a longer step than a tick on schedule. Ticks exactly on schedule are guarded as in
        simulation."""
        api = self.api
        if api is None:
            raise RuntimeError("Lite6Backend: connect() first (or the backend was shut down)")
        now = self._clock()
        if self._t_last_send is not None and now - self._t_last_send < dt:
            dt = max(now - self._t_last_send, MIN_SPACING_S)
        self._t_last_send = now
        result = self.guard.guard(pose, dt)
        code = int(api.set_servo_angle_j(result.q_cmd.tolist(), is_radian=True))
        q_actual = self.q_actual = self._latest_angles()

        self._consecutive_errors = self._consecutive_errors + 1 if code != 0 else 0
        if self._consecutive_errors >= self.cfg.max_consecutive_errors:
            self._fail(f"{self._consecutive_errors} non-zero SDK codes in a row from set_servo_angle_j (last {code}: "
                       f"1 = controller error, 9 = not ready, -1 = not connected)")
        if api.error_code:
            self._fail(f"controller error {api.error_code}")
        if api.state in PAUSED_OR_STOPPED:
            self._fail(f"the arm is paused or stopped (state {api.state}): stop button, emergency stop or an error")
        gap = np.degrees(np.max(np.abs(result.q_cmd - q_actual)))
        if gap > TRACKING_LIMIT_DEG:
            self._fail(f"the streamed target is {gap:.1f} deg from the arm's reported angles (limit "
                       f"{TRACKING_LIMIT_DEG} deg): the arm is not following")
        return ArmFeedback(result.q_cmd, q_actual, result.flags, code)

    # -- stop -------------------------------------------------------------------------------------------------------
    def shutdown(self):
        """Stop the arm (state 4) and disconnect. Safe to call twice and before connect(); never raises (a lost
        connection is logged: the controller then holds its last target).

        A Ctrl+C pressed while the stop is under way (people press it again when the arm doesn't stop at once) is
        logged and swallowed: it counts as one failed try, and the stop is tried again rather than abandoned with the
        arm still enabled in Mode 1."""
        api, self.api = self.api, None
        if api is None:
            return
        stopped = False
        for _ in range(STOP_TRIES):
            try:
                code = api.set_state(4)
            except KeyboardInterrupt:
                log.warning("Lite6Backend.shutdown: Ctrl+C during the stop; trying the stop again")
                continue
            except Exception as e:        # the connection may be gone already
                log.warning("Lite6Backend.shutdown: set_state(4) raised %r", e)
                break
            if code == 0:
                stopped = True
                break
            log.warning("Lite6Backend.shutdown: set_state(4) returned SDK code %s", code)
        try:
            api.disconnect()
        except (Exception, KeyboardInterrupt) as e:
            log.warning("Lite6Backend.shutdown: disconnect raised %r", e)
        _say("stopped (state 4) and disconnected" if stopped else "disconnected (the stop command did not confirm)")

    # -- helpers ----------------------------------------------------------------------------------------------------
    def _latest_angles(self):
        """The six joint angles from the SDK's report thread, rad (the SDK reports 7; the 7th is unused)."""
        return np.array(self.api.angles[:6], float)

    def _read_angles(self):
        """A blocking read of the six joint angles, rad (start-up only)."""
        code, angles = self.api.get_servo_angle(is_radian=True)
        self._check(code, "get_servo_angle")
        return np.array(angles[:6], float)

    def _error_warn(self):
        """A blocking read of (controller error code, warn code): fresh whatever the report socket carries."""
        code, (error, warn) = self.api.get_err_warn_code()
        self._check(code, "get_err_warn_code")
        return error, warn

    def _wait_for(self, condition, timeout_s):
        """Poll condition() every WAIT_POLL_S for up to timeout_s (counted in polls, so a test's no-op sleep
        still ends). -> whether it became true."""
        for _ in range(max(1, round(timeout_s / WAIT_POLL_S))):
            if condition():
                return True
            self._sleep(WAIT_POLL_S)
        return bool(condition())

    @staticmethod
    def _check(code, what):
        if code != 0:
            raise RuntimeError(f"{what} failed: SDK code {code}")

    def _fail(self, message):
        """Stop the arm now (the loop's `finally` would too, a tick later) and raise."""
        self.shutdown()
        raise RuntimeError("Lite 6 streaming stopped: " + message)


# -- the model's TCP in the flange frame -----------------------------------------------------------------------------
def tcp_offset_from_model(arm):
    """[x, y, z (mm), roll, pitch, yaw (rad)] of the model's TCP site in the flange frame, for Tool.tcp_offset and
    set_tcp_offset: the constant transform from the model's `flange` site to its TCP site (for the bounce model, the
    `paddle_face` site: x along the handle, z out of the face), in the RPY convention of rpy_to_matrix. With the
    default paddle: [55.6, 0, 77.5, pi, -pi/2, 0], the face 55.6 mm out along flange x (beside the wrist,
    scene.LAYOUT face_x) and 77.5 mm along the tool axis (face_z). Pitch -90 deg is the RPY gimbal lock: roll and yaw
    are then not unique, and matrix_to_rpy puts it all in roll."""
    q0 = np.zeros(6)                      # any joint angles: both sites sit on link6
    p_flange, R_flange = arm.flange_pose(q0)
    p_face, R_face = arm.fk(q0)
    p_mm = R_flange.T @ (p_face - p_flange) * 1000.0
    rpy = matrix_to_rpy(R_flange.T @ R_face)
    return [float(v) + 0.0 for v in np.concatenate([np.round(p_mm, 6), rpy])]    # + 0.0: no -0.0 in printouts


def rpy_to_matrix(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), rad: our assumption for UFACTORY's roll/pitch/yaw (module docstring)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), \
        math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix_to_rpy(R):
    """Inverse of rpy_to_matrix -> (roll, pitch, yaw), rad, pitch in [-pi/2, pi/2]. At the gimbal lock (pitch
    +/-90 deg) only roll -/+ yaw is defined: yaw is set to 0."""
    R = np.where(np.abs(R) < 1e-12, 0.0, np.asarray(R, float))    # no -0.0 noise: atan2 would flip pi to -pi
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if math.hypot(R[0, 0], R[1, 0]) > 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])
    if pitch > 0:
        return math.atan2(R[0, 1], R[1, 1]), pitch, 0.0
    return math.atan2(0.0 - R[0, 1], R[1, 1]), pitch, 0.0


# -- printing -------------------------------------------------------------------------------------------------------
def _say(message):
    """Start-up and shutdown progress: rare, and a person is watching the arm, so it is printed, not logged."""
    print("lite6: " + message, flush=True)


def _fmt_deg(q):
    return "[" + ", ".join(f"{math.degrees(v):7.2f}" for v in q) + "] deg"


def _fmt_offset(offset):
    return "[{:.1f}, {:.1f}, {:.1f}] mm, rpy [{:.1f}, {:.1f}, {:.1f}] deg".format(
        *offset[:3], *(math.degrees(a) for a in offset[3:]))


def deg(a):
    return math.degrees(a)
