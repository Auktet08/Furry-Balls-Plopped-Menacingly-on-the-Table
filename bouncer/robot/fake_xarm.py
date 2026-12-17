"""A test double of the xArm SDK's XArmAPI (xarm.wrapper.xarm_api), for bouncer/robot/lite6.py and
bouncer/tools/lite6_check.py.

Implements only the methods and properties those two use, with the SDK's signatures and units (lengths mm; angles
in radians when is_radian, else degrees, the default following the constructor's is_radian). It records every call
in order (`calls`, a list of (name, args, kwargs)), and models just enough of the controller to catch mistakes:

    mode and state   set_mode(m) takes effect at the next set_state(0) (UFACTORY's examples always follow
                     set_mode with set_state(0)); set_state(0) reports state 2 (ready), set_state(4) state 4
    motion           set_servo_angle moves instantly to the target (plus `move_shortfall`, to model an arm that
                     stops short); set_servo_angle_j sets the angles to the target
    violations       `violations` lists anything the real arm would reject or that would be unsafe: a motion
                     command while disabled or stopped, set_servo_angle outside Mode 0, set_servo_angle_j outside
                     Mode 1, or a streamed target more than JUMP_LIMIT_DEG from the current angles

Fault injection: `error` and `warn` (the controller's codes; a motion command then returns 1, as the SDK does when
the reply carries the error flag), `codes[name]` (a list of return codes the next calls of that method return),
`raises[name]` (an exception that method raises), `report_angles` (what the report thread shows instead of the
true angles, e.g. a stale list).

With `kinematics` (a scene.Arm) the fake also answers pose queries (get_position, get_position_aa,
get_forward_kinematics) from that model, with the TCP offset applied in `rpy_convention` ("zyx": our assumption,
R = Rz Ry Rx; "xyz": R = Rx Ry Rz, a controller that disagrees) and `joint_zero_error` (rad) added to the angles
first (an arm whose zeros differ from the model's). That makes it a stand-in for lite6_check's --fake run.

Set-up helpers that are not SDK methods (and are not recorded): place(q, tcp_offset) puts the arm somewhere; `names`
lists the methods called so far.
"""

import math

import mujoco
import numpy as np

from bouncer.robot.lite6 import matrix_to_rpy, rpy_to_matrix

JUMP_LIMIT_DEG = 2.0                      # 250 Hz at 180 deg/s is 0.72 deg per tick


class FakeXArmAPI:
    def __init__(self, port=None, is_radian=False, do_not_open=False, kinematics=None, rpy_convention="zyx",
                 joint_zero_error=None, **kwargs):
        self.port = port
        self._is_radian = is_radian
        self.kwargs = kwargs
        self.calls = []
        self.violations = []
        self.codes = {}
        self.raises = {}
        self.error = 0
        self.warn = 0
        self.report_angles = None
        self.move_shortfall = np.zeros(6)
        self.kinematics = kinematics
        self.rpy_convention = rpy_convention
        self.joint_zero_error = np.zeros(6) if joint_zero_error is None else np.asarray(joint_zero_error, float)
        self._connected = False
        self._enabled = False
        self._mode = 0
        self._pending_mode = 0
        self._state = 2
        self._angles = np.zeros(7)            # rad; the 7th is unused on a 6-axis arm, as in the SDK
        self._tcp_offset = np.zeros(6)        # mm, rad
        self._tcp_load = [0.0, [0.0, 0.0, 0.0]]
        self.last_move = None                 # (target rad, speed rad/s, mvacc rad/s^2, timeout s) of set_servo_angle
        if not do_not_open:
            self._connected = True            # the real constructor connects unless do_not_open

    # -- helpers ------------------------------------------------------------------------------------------------------
    def _call(self, name, *args, **kwargs):
        """Record the call; raise or return an injected code if one is set (None: carry on)."""
        self.calls.append((name, args, kwargs))
        if name in self.raises:
            raise self.raises[name]
        queue = self.codes.get(name)
        if queue:
            return queue.pop(0)
        return None

    def _rad(self, is_radian):
        return self._is_radian if is_radian is None else is_radian

    def _out(self, values, is_radian):
        """Angles (rad) out in the unit asked for."""
        return [float(v) if self._rad(is_radian) else math.degrees(v) for v in values]

    def _in(self, values, is_radian):
        return np.array([float(v) if self._rad(is_radian) else math.radians(v) for v in values])

    def _motion_refused(self, name):
        """The SDK's return code for a motion command the controller refuses, or None."""
        if not self._connected:
            return -1                         # APIState.NOT_CONNECTED
        if self.error:
            return 1                          # the reply's error flag (APIState.HAS_ERROR)
        if not self._enabled or self._state >= 3:
            self.violations.append(f"{name} while {'disabled' if not self._enabled else f'state {self._state}'}")
            return 9                          # STATE_NOT_READY
        return None

    def place(self, q, tcp_offset=None):
        """Test set-up, not an SDK method: put the arm at joint angles q (rad) and, if given, its TCP offset
        [mm, rad] (as if set earlier, e.g. in UFACTORY Studio). Not recorded as a call."""
        self._angles[:6] = np.asarray(q, float)[:6]
        if tcp_offset is not None:
            self._tcp_offset = np.asarray(tcp_offset, float)

    @property
    def names(self):
        """The method names called so far, in order."""
        return [c[0] for c in self.calls]

    # -- connection ---------------------------------------------------------------------------------------------------
    def connect(self, port=None, baudrate=None, timeout=None, axis=None, **kwargs):
        self._call("connect", port=port)
        self._connected = True

    def disconnect(self):
        self._call("disconnect")
        self._connected = False

    @property
    def connected(self):
        return self._connected

    @property
    def default_is_radian(self):
        return self._is_radian

    @property
    def version(self):
        return "6,9,FAKE0000000000,FAKE0000000000,v2.0.0"

    @property
    def version_number(self):
        return 2, 0, 0

    @property
    def axis(self):
        return 6

    @property
    def device_type(self):
        return 9

    @property
    def sn(self):
        return "FAKE0000000000"

    # -- status -------------------------------------------------------------------------------------------------------
    @property
    def mode(self):
        return self._mode

    @property
    def state(self):
        return self._state

    @property
    def error_code(self):
        return self.error

    @property
    def warn_code(self):
        return self.warn

    @property
    def collision_sensitivity(self):
        return 3

    def get_err_warn_code(self, show=False, lang='en'):
        code = self._call("get_err_warn_code")
        return (code if code is not None else 0), [self.error, self.warn]

    def clean_error(self):
        code = self._call("clean_error")
        self.error = 0
        return code if code is not None else 0

    def clean_warn(self):
        code = self._call("clean_warn")
        self.warn = 0
        return code if code is not None else 0

    def motion_enable(self, enable=True, servo_id=None):
        code = self._call("motion_enable", enable=enable, servo_id=servo_id)
        if code is not None:
            return code
        self._enabled = bool(enable)
        return 0

    def set_mode(self, mode=0, detection_param=0):
        code = self._call("set_mode", mode)
        if code is not None:
            return code
        self._pending_mode = mode
        return 0

    def set_state(self, state=0):
        code = self._call("set_state", state)
        if code is not None:
            return code
        if not self._connected:
            return -1
        if state == 0:
            self._mode = self._pending_mode
            self._state = 2
        else:
            self._state = state
        return 0

    # -- settings -----------------------------------------------------------------------------------------------------
    def set_tcp_load(self, weight, center_of_gravity, wait=False, **kwargs):
        code = self._call("set_tcp_load", weight, center_of_gravity, wait=wait)
        if code is not None:
            return code
        self._tcp_load = [float(weight), [float(v) for v in center_of_gravity]]
        return 0

    def set_tcp_offset(self, offset, is_radian=None, wait=True, **kwargs):
        code = self._call("set_tcp_offset", offset, is_radian=is_radian, wait=wait)
        if code is not None:
            return code
        rad = self._rad(is_radian)
        self._tcp_offset = np.array([float(v) if i < 3 or rad else math.radians(v) for i, v in enumerate(offset)])
        return 0

    @property
    def tcp_offset(self):
        return [float(v) if i < 3 or self._is_radian else math.degrees(v) for i, v in enumerate(self._tcp_offset)]

    @property
    def tcp_load(self):
        return self._tcp_load

    # -- joints -------------------------------------------------------------------------------------------------------
    @property
    def angles(self):
        """What the report thread last filled in (no call recorded: it is a plain attribute read in the SDK)."""
        a = self._angles if self.report_angles is None else np.asarray(self.report_angles, float)
        return self._out(a, None)

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False):
        code = self._call("get_servo_angle", is_radian=is_radian)
        return (code if code is not None else 0), self._out(self._angles, is_radian)

    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs):
        code = self._call("set_servo_angle", angle=angle, speed=speed, mvacc=mvacc, is_radian=is_radian, wait=wait,
                          timeout=timeout)
        if code is not None:
            return code
        refused = self._motion_refused("set_servo_angle")
        if refused is not None:
            return refused
        if self._mode != 0:
            self.violations.append(f"set_servo_angle in mode {self._mode}")
        target = self._in(angle, is_radian)
        rad = self._rad(is_radian)
        self.last_move = (target, None if speed is None else (speed if rad else math.radians(speed)),
                          None if mvacc is None else (mvacc if rad else math.radians(mvacc)), timeout)
        self._angles[:6] = target[:6] + self.move_shortfall
        return 0

    def set_servo_angle_j(self, angles, speed=None, mvacc=None, mvtime=None, is_radian=None, **kwargs):
        code = self._call("set_servo_angle_j", list(angles), is_radian=is_radian)
        if code is not None:
            return code
        refused = self._motion_refused("set_servo_angle_j")
        if refused is not None:
            return refused
        if self._mode != 1:
            self.violations.append(f"set_servo_angle_j in mode {self._mode}")
        target = self._in(angles, is_radian)[:6]
        jump = math.degrees(float(np.max(np.abs(target - self._angles[:6]))))
        if jump > JUMP_LIMIT_DEG:
            self.violations.append(f"set_servo_angle_j jump of {jump:.2f} deg")
        self._angles[:6] = target
        return 0

    # -- poses (only with `kinematics`) -------------------------------------------------------------------------------
    def _tcp_pose(self, q):
        """(position mm, rotation) of the TCP for joint angles q (rad), in this fake arm's own kinematics."""
        p_flange, R_flange = self.kinematics.flange_pose(np.asarray(q, float)[:6] + self.joint_zero_error)
        R_offset = self._rpy_matrix(*self._tcp_offset[3:])
        return p_flange * 1000.0 + R_flange @ self._tcp_offset[:3], R_flange @ R_offset

    def _rpy_matrix(self, roll, pitch, yaw):
        if self.rpy_convention == "zyx":
            return rpy_to_matrix(roll, pitch, yaw)
        Rx, Ry, Rz = rpy_to_matrix(roll, 0, 0), rpy_to_matrix(0, pitch, 0), rpy_to_matrix(0, 0, yaw)
        return Rx @ Ry @ Rz

    def _matrix_rpy(self, R):
        if self.rpy_convention == "zyx":
            return matrix_to_rpy(R)
        r, p, y = matrix_to_rpy(R.T)          # R = Rx Ry Rz  <=>  R^T = Rz(-y) Ry(-p) Rx(-r)
        return -r, -p, -y

    def _pose_out(self, p_mm, R, is_radian):
        return [float(v) for v in p_mm] + self._out(self._matrix_rpy(R), is_radian)

    def get_position(self, is_radian=None):
        code = self._call("get_position", is_radian=is_radian)
        p, R = self._tcp_pose(self._angles)
        return (code if code is not None else 0), self._pose_out(p, R, is_radian)

    def get_position_aa(self, is_radian=None):
        code = self._call("get_position_aa", is_radian=is_radian)
        p, R = self._tcp_pose(self._angles)
        quat, rotvec = np.zeros(4), np.zeros(3)
        mujoco.mju_mat2Quat(quat, R.reshape(9))
        mujoco.mju_quat2Vel(rotvec, quat, 1.0)
        return (code if code is not None else 0), [float(v) for v in p] + self._out(rotvec, is_radian)

    def get_forward_kinematics(self, angles, input_is_radian=None, return_is_radian=None):
        code = self._call("get_forward_kinematics", list(angles), input_is_radian=input_is_radian,
                          return_is_radian=return_is_radian)
        p, R = self._tcp_pose(self._in(angles, input_is_radian))
        return (code if code is not None else 0), self._pose_out(p, R, return_is_radian)
