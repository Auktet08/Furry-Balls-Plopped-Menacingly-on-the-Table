"""Every input of a sim run, as plain dataclasses with a JSON round-trip.

A result folder stores the exact RunConfig it ran with (config.json), so any run can be repeated from its folder.
Units: metres, seconds, radians unless a field name says otherwise.
"""

import dataclasses
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

G = 9.81
LITE6_FACE = [0.0, 0.40, 0.25]       # Lite 6 working point and handle heading (see RunConfig.face)
LITE6_HEADING = 45.0
SHAPE = {"shape_acc": 5.0, "shape_acc_xy": 0.5, "shape_tilt_acc": 1.0}   # Lite 6 target shaper (ControllerConfig;
                                     # sim/README.md, "Lite 6: retuned for 20 rad/s^2")


@dataclass
class PhysicsConfig:
    dt: float = 0.0005               # physics step, s
    g: float = G
    ball_r: float = 0.020            # 40 mm ping-pong ball
    ball_mass: float = 0.0027
    cd: float = 0.47                 # drag coefficient; F = -1/2 rho Cd A |v| v
    rho: float = 1.2
    e_n: float = 0.85                # normal restitution (placeholder until measured on the paddle)
    e_t: float = 0.8                 # tangential restitution, relative to the paddle
    paddle_radius: float = 0.075     # face radius, m
    paddle_rc: float | None = None   # None: flat face; else radius of the concave spherical cap, m
    mount: str = "clamp"             # "clamp": standard paddle held by a light handle clamp on the flange (Lite 6);
                                     # "hande": held by a Robotiq Hand-E (UR configs); "flange": disc on the flange
    arm: str = "lite6"               # "lite6": UFACTORY Lite 6 (2026-12-15); "ur10e": the arm of the earlier passes
                                     # (2026-12-14); "ur5e": the model of the first three passes, which configs saved
                                     # before the UR10e load as (scene.ARMS)
    cell: bool = False               # put the arm in the cell: its keep-out boxes (workspace_bounds/bounds.yaml) drawn
                                     # in the scene and the floor at the cell's floor (look only; no collisions)


@dataclass
class CommandPathConfig:
    lag: float = 0.040               # total effective lag (dead time + filter group delay), s
    dead_share: float = 0.5          # share of `lag` that is pure dead time; the rest is the filter's 2*tau
    jitter: float = 0.002            # +/- uniform jitter on the dead time per control tick, s
    qd_max: list = field(default_factory=lambda: [math.pi] * 6)
                                     # joint speed clamp per joint, rad/s. Lite 6: 180 deg/s on all six (datasheet).
                                     # UR10e configs hold base and shoulder 120 deg/s, elbow and wrists 180 deg/s;
                                     # configs saved before the UR10e hold one number, pi (UR5e), and load as they ran.
    qdd_max: float = 20.0            # joint acceleration clamp, rad/s^2. Lite 6: 1145 deg/s^2 (UFACTORY's joint
                                     # motion limit). UR configs hold 40, a placeholder (not published for servoJ).
    dt: float = 0.002                # control period (500 Hz)


@dataclass
class CameraConfig:
    rate: float = 120.0              # frames per second
    jitter: float = 0.001            # +/- uniform exposure-time jitter, s
    late_frac: float = 0.04          # share of frames missing (interval over 1.5 periods)
    alias_frac: float = 0.2          # share of time in stretches whose stamps are one frame late (taped take: 22%
                                     # of frames needed the tracker's one-frame alias choice)
    alias_stretch: float = 0.5       # mean length of an alias stretch, s
    noise: float = 0.00109           # per-axis Gaussian position noise, m (fitted from the taped take)
    latency: float = 0.025           # glass-to-glass latency before a frame reaches the controller, s
    dropout_window: float = 0.168    # frames hidden around each contact, total window, s (racket-hidden contacts)
    calib_offset: list = field(default_factory=lambda: [0.0, 0.0, 0.0])      # camera-to-robot calibration error, m
    calib_rotvec_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # ... and rotation (axis * angle), deg


@dataclass
class StrokeConfig:
    apex: float = 0.25               # target apex above the impact point, m
    a_impact: float = -G / 2         # paddle acceleration at impact, m/s^2
    e_design: float | None = None    # restitution used for the design; None: the run's e_n
    cd_design: float = 0.47          # drag used for the design (nominal; a run's true Cd may differ)
    amp_comp: bool = True            # divide the commanded amplitude by the command path's gain
    ramp: float = 0.5                # amplitude ramp at start, s
    shape: str = "sine"              # "sine", "lowpeak" (peak speed 1.25x the impact speed), "still" (drop tests)


@dataclass
class MirrorConfig:
    """The mirror law (sim/mirror.py): paddle height z_nom - alpha (ball height one assumed lag ahead - z_nom)."""
    alpha0: float | None = None      # alpha at the target apex; None: the steady bounce's paddle speed over ball speed
                                     # at impact, with drag, for the assumed e_n (the stroke design's u / v_in)
    energy_gain: float = 0.6         # alpha per metre of apex error: alpha = alpha0 + gain (target apex - E/g)
    alpha_min: float = 0.0
    alpha_max: float = 0.3
    z_nom: float = 0.0               # face height at impact, relative to the working point, m
    lag_err: float = 0.0             # assumed lag = the cell's command-path lag + this, s
    e_assumed: float | None = None   # restitution for the predicted rebound; None: the run's e_n
    blend: float = 0.05              # a new flight's fit takes over from the predicted rebound over this long, s
    hold_share: float = 0.5          # after a contact the paddle keeps rising on the incoming mirror path for this
                                     # share of the assumed lag (look-ahead time), so the arm's smoothing can't turn
                                     # it round before the ball arrives ...
    rejoin_frac: float = 0.75        # ... then joins the rebound's mirror path smoothly (C1) by this share of the
                                     # rebound's flight, instead of reversing at the contact
    ease_first: bool = True          # first fall after a drop: alpha eases from the value that matches the start
                                     # pose to the flight's alpha by the predicted contact (no jump at the first fit)


RHYTHM_STAGES = [1, 2, 3, 4, 5]
MIRROR_STAGES = [1, 2, 3, 4]     # the mirror ladder (sim/README.md, "Third pass")


@dataclass
class ControllerConfig:
    stages: list | None = None       # None: the strategy's default (rhythm: RHYTHM_STAGES; mirror: MIRROR_STAGES).
                                     # Rhythm: 1 open-loop stroke, 2 follow, 3 tilt, 4 integral, 5 timing.
                                     # Mirror: 1 vertical mirror, 2 follow, 3 tilt, 4 integral (no stage 5)
    model_dead_share: float = 0.5    # the controller's own command-path model: dead-time share of the cell's lag
    commit_delay: float = 0.0        # commitment this long after the apex event, s
    timing_band: float = 0.030       # stage 5: impact-time error the rhythm absorbs, s
    timing_gain: float = 0.3         # stage 5: share of an in-band error corrected per bounce
    shift_margin: float = 0.02       # stage 5: a phase shift ends this long before (impact - lag), s
    shift_rate_max: float = 1.0      # stage 5: peak extra phase rate, as a share of the stroke's phase rate
    follow_speed: float = 0.25       # stage 2: horizontal set-point rate limit, m/s
    follow_max: float = 0.05         # stage 2: horizontal set-point limit from the working point, m
    tilt_max_deg: float = 6.0        # stage 3: tilt clamp
    tilt_gain: float = 1.0           # stage 3: share of the reflection-law tilt applied
    tilt_rate_deg: float = 20.0      # stage 3: mean speed of a tilt change (smooth cosine move), deg/s
    level_first: bool | None = None  # stage 3: keep the face level at the first commitment after a drop (made
                                     # from a few frames of the first fall, whose sideways speed is mostly noise).
                                     # None: the strategy's default (mirror: on; rhythm: off)
    ki: float = 0.3                  # stage 4: tilt per summed drift, rad/m (loop gain per bounce ~ki * 1.8 m/rad)
    pred_err_t: float = 0.0          # tolerance study: each committed impact-time prediction off by +/- this, s
    pred_err_x: float = 0.0          # ... and each impact-position prediction off by this, random direction, m
    shape_acc: float | None = SHAPE["shape_acc"]   # target shaper (sim/shaper.py): vertical paddle acceleration
                                     # limit, m/s^2 (Lite 6). None: off, the controller's target goes to the IK as it
                                     # is (the UR arms, and every config saved before the shaper)
    shape_acc_xy: float | None = SHAPE["shape_acc_xy"]   # ... horizontal limit per axis, m/s^2; None: shape_acc
    shape_speed: float = 0.5         # ... paddle speed limit per axis, m/s (Lite 6 TCP limit 0.5 m/s)
    shape_tilt_acc: float = SHAPE["shape_tilt_acc"]      # ... face-normal acceleration limit, rad/s^2


@dataclass
class DropConfig:
    dx: float = 0.0                  # release point offset from the paddle centre, m
    dy: float = 0.0
    height: float = 0.25             # release height of the ball's bottom above the mid-stroke face, m
    phase: float | None = None       # stroke phase at release, rad; None: the designed phase (lands on time)
    release_err: float = 0.0         # with phase None: the release comes this long after the on-time moment, s
    cue_height: float | None = None  # with phase None: the on-time moment is worked out for this height instead
                                     # of the drop's own (a cue timed for a marked height), m
    t_settle: float = 1.0            # stroke runs this long before the release, s
    tilt_bias_deg: list = field(default_factory=lambda: [0.0, 0.0])   # TCP tilt bias about x, y, degrees
    slip_deg_per_hit: float = 0.0    # grip slip: the face tips this much per impact, always the same way (about
                                     # the horizontal axis across the handle, the impacts' lever), degrees
    slip_sd_deg: float = 0.0         # ... plus a random tip per impact about either horizontal axis, sd degrees


@dataclass
class RunConfig:
    duration: float = 10.0           # bouncing time after the release, s
    seed: int = 0
    strategy: str = "mirror"         # "mirror": the mirror law; "rhythm": the stroke and its trims (kept as a baseline)
    face: list = field(default_factory=lambda: list(LITE6_FACE))   # mid-stroke paddle-face centre, robot frame
                                     # (Lite 6 working pose: good margins and the least joint acceleration per
                                     # paddle acceleration; the UR10e's was (0, 1.15, 0.30) and the UR5e's
                                     # (0, 0.85, 0.30), both at heading 90, which their configs carry)
    handle_heading_deg: float | None = LITE6_HEADING   # handle direction (face centre away from the gripper),
                                              # degrees from the robot's +x; None: free (flange mount)
    physics: PhysicsConfig = field(default_factory=PhysicsConfig)
    command: CommandPathConfig = field(default_factory=CommandPathConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    stroke: StrokeConfig = field(default_factory=StrokeConfig)
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    mirror: MirrorConfig = field(default_factory=MirrorConfig)
    drop: DropConfig = field(default_factory=DropConfig)

    def to_dict(self):
        return dataclasses.asdict(self)

    def stages(self):
        """The controller stages this run uses."""
        if self.controller.stages is not None:
            return list(self.controller.stages)
        return list(RHYTHM_STAGES if self.strategy == "rhythm" else MIRROR_STAGES)

    def level_first(self):
        """Whether the first commitment after a drop keeps the face level."""
        if self.controller.level_first is not None:
            return self.controller.level_first
        return self.strategy == "mirror"

    @classmethod
    def for_arm(cls, arm):
        """The default run on `arm`, with that arm's working point, paddle mount and joint clamps (ARM_DEFAULTS)."""
        c = cls()
        a = ARM_DEFAULTS[arm]
        c.physics.arm, c.physics.mount, c.face = arm, a["mount"], list(a["face"])
        c.handle_heading_deg = a["heading"]
        c.command.qd_max, c.command.qdd_max = list(a["qd_max"]), a["qdd_max"]
        if not a["shaper"]:
            c.controller.shape_acc = None
        return c

    @classmethod
    def from_dict(cls, d):
        if "arm" not in d.get("physics", {"arm": None}):         # saved before the UR10e: the UR5e
            d = {**d, "physics": {**d["physics"], "arm": "ur5e"}}
        if "mount" not in d.get("physics", {"mount": None}):     # saved before the gripper mount: the flange disc
            d = {**d, "physics": {**d["physics"], "mount": "flange"}, "handle_heading_deg": None}
        if "strategy" not in d:                                  # saved before the mirror law: the rhythm
            d = {**d, "strategy": "rhythm"}
        if "level_first" not in d.get("controller", {"level_first": None}):   # saved before that switch: the
            d = {**d, "controller": {**d["controller"], "level_first": False}}  # first commitment tilted
        if "shape_acc" not in d.get("controller", {"shape_acc": None}):       # saved before the target shaper: off
            d = {**d, "controller": {**d["controller"], "shape_acc": None}}
        if "ease_first" not in d.get("mirror", {"ease_first": None}):         # saved before the eased first fall
            d = {**d, "mirror": {**d["mirror"], "ease_first": False}}
        return _from_dict(cls, d)

    def save(self, path):
        Path(path).write_text(json.dumps(self.to_dict(), indent=1))

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text()))

    def copy(self):
        return RunConfig.from_dict(self.to_dict())


# Per arm: what RunConfig.for_arm sets. The Lite 6 values are RunConfig's defaults.
ARM_DEFAULTS = {
    "lite6": {"face": LITE6_FACE, "heading": LITE6_HEADING, "mount": "clamp", "qd_max": [math.pi] * 6, "qdd_max": 20.0, "shaper": True},
    "ur10e": {"face": [0.0, 1.15, 0.30], "heading": 90.0, "mount": "hande", "qd_max": [2 * math.pi / 3] * 2 + [math.pi] * 4,
              "qdd_max": 40.0, "shaper": False},
    "ur5e": {"face": [0.0, 0.85, 0.30], "heading": 90.0, "mount": "hande", "qd_max": [math.pi] * 6, "qdd_max": 40.0,
             "shaper": False},
}


def _from_dict(cls, d):
    kw = {}
    for f in dataclasses.fields(cls):
        if f.name not in d:
            continue
        v = d[f.name]
        kw[f.name] = _from_dict(f.type, v) if dataclasses.is_dataclass(f.type) and isinstance(v, dict) else v
    return cls(**kw)
