"""The bounce task's settings, as plain dataclasses with a JSON round-trip (the machinery is in bouncer/config.py).

Two groups:

  ControlConfig   what the control process uses on the real arm AND in simulation: the predictor, the mirror law,
                  the lateral/tilt controller, the safety guard and the loop. Nothing in it describes the true world.
  RunConfig       one simulated episode: a ControlConfig plus the simulated world (ball physics, camera model, the
                  arm's response to joint targets, and the hand drop). Result folders store it as config.json, so a
                  run can be repeated from its folder.

Units: metres, seconds, radians, unless a field name says otherwise (`_deg`, `_hz`, `_s`).
Frame: the Lite 6 base frame (z up, against gravity), the frame workspace_bounds/bounds.yaml uses.
"""

import dataclasses
import json
from dataclasses import dataclass, field
from pathlib import Path

from bouncer.config import LITE6_QD_MAX, LITE6_QDD_MAX, G, GuardConfig, apply_overrides, dataclass_from_dict

# ---- control process ------------------------------------------------------------------------------------------------

@dataclass
class LoopConfig:
    """The fixed-rate control loop (bouncer/bounce/control/loop.py)."""
    rate_hz: float = 250.0            # control ticks per second (Lite 6 Mode 1 joint streaming: 100-250 Hz)
    stale_track_s: float = 0.25       # no ball point for this long: the episode ends and the paddle parks
    park_speed: float = 0.10          # m/s: how fast the paddle eases back to the park pose after an episode
    park_tilt_speed_deg: float = 10.0  # deg/s: ... and how fast its face levels


@dataclass
class PredictorConfig:
    """The ball predictor (bouncer/bounce/control/predictor.py): fixed-g arc fits and bounce/apex events."""
    min_points: int = 4               # points of the current flight needed before it is fitted
    release_drop: float = 0.010       # first fall: the ball must be this far below its highest point (m) ...
    release_fit_rms_max: float = 0.004  # ... and the fixed-g fit of the falling points this good (m rms) to count
                                      # as a release (a hand lowering the ball slowly is not a free fall)
    break_distance: float = 0.05      # a point this far from the current arc's prediction ends the flight (m):
                                      # the ball was caught or knocked, so the predictor waits for a new release


@dataclass
class MirrorConfig:
    """The fast vertical loop (bouncer/bounce/control/mirror.py): face height = nominal - alpha x (ball height one lag
    ahead)."""
    tau_lag: float = 0.040            # assumed arm lag (look-ahead time), s; tau_lag in the design notes
    h_target: float = 0.25            # target apex above the contact height, m
    alpha_0: float = 0.099            # alpha at the target apex: the steady bounce's paddle speed / ball speed at
                                      # impact, with drag, for e_n = 0.85 (ballistics.steady_bounce)
    energy_gain: float = 0.6          # k_E: alpha per metre of apex error, alpha = alpha_0 + k_E (h_target - h)
    alpha_max: float = 0.30
    refit_blend_s: float = 0.050      # T_b: a change of curve is blended in over this long, s
    hold_share: float = 0.5           # after a contact the paddle keeps rising for this share of tau_lag
    first_fall_ease: bool = True      # first fall after a drop: the mirror eases in from where the paddle waits
    first_fall_from: str = "apex_pose"   # where the paddle waits for a drop, and so where the first-fall ease
                                      # starts: "apex_pose" (the mirror's pose for the target apex, alpha_0 x
                                      # h_target = 2.5 cm below nominal, alpha easing from the value that matches
                                      # it; the code before the refactor) | "nominal" (the nominal height, the
                                      # mirror term easing in from 0: low drops then meet a paddle that isn't
                                      # rising, 15 dead balls in 200; docs/control-and-simulation.md "Results")
    # How each piece works (bouncer/bounce/control/mirror.py's docstring). Defaults: the winners of the comparison on
    # the standard drops (docs/control-and-simulation.md, "Results"); the design notes' choice is the other one.
    bridge: str = "rebound"           # after a predicted contact, until the new flight is fitted: "rebound" |
                                      # "old_arc" (the design notes)
    turn: str = "cubic"               # the paddle's turn at a contact: "cubic" | "hold" (the design notes)
    blend_on: str = "new_flight"      # blend on: "new_flight" (a new flight's first fit) | "refit" (every refit,
                                      # the design notes)
    alpha_from: str = "fit"           # "fit" (from each flight's own fit) | "apex" (committed once per bounce, the
                                      # design notes)
    e_assumed: float = 0.85           # bridge "rebound": the restitution the predicted rebound assumes
    rejoin_frac: float = 0.75         # turn "cubic": the paddle rejoins the new flight's mirror path by this share
                                      # of that flight


@dataclass
class LateralConfig:
    """The slow lateral and tilt controller (bouncer/bounce/control/lateral.py): one commitment per bounce, near the
    apex."""
    follow_box_radius: float = 0.055  # r_box: the face centre follows the predicted impact point within this, m
    follow_speed: float = 0.25        # m/s: horizontal slew rate of the face centre
    drift_gain: float = 0.3           # k_I: face tilt per metre of impact drift per bounce, rad/m (design notes:
                                      # 0.15; 0.3 was the old controller's, and passes 10 points more)
    tilt_max_deg: float = 6.0         # face tilt clamp, per axis (roll, pitch)
    tilt_slew_deg_s: float = 20.0     # face tilt slew rate
    freeze_before_impact_s: float = 0.070   # no lateral or tilt motion this close before a predicted impact
    level_through_bounce: int = 0     # bounces 0..this keep the face level (a hand drop's first frames can't
                                      # measure sideways speed). Design notes: 1; 0 passes 14 points more


@dataclass
class ShaperConfig:
    """The Cartesian target shaper (bouncer/bounce/control/shaper.py): the pose command's corners rounded off before the
    guard's IK, so the joints stay in step. Limits per axis of the face centre, and per component of the face normal."""
    enabled: bool = True              # (not in the design notes; without it no drop passes)
    acc_z: float = 5.0                # m/s^2, vertical: what the mirror's turn at a contact needs (4 loses 7 points
                                      # to dead balls), though at the working pose it asks ~24 rad/s^2 of joint 2
    acc_xy: float = 0.5               # m/s^2, horizontal per axis (4.5-6 rad/s^2 per m/s^2 sideways)
    speed: float = 0.5                # m/s per axis (the Lite 6's TCP speed limit)
    tilt_acc: float = 1.0             # rad/s^2 on each component of the face normal (small angles)


@dataclass
class ControlConfig:
    """Everything the control process needs. The world-model numbers here (g, ball radius) are the controller's
    beliefs; a simulated run's true values are in PhysicsConfig."""
    face_nominal: list = field(default_factory=lambda: [0.0, 0.40, 0.25])
                                      # paddle-face centre at the working pose, base frame, m (good joint margins and
                                      # the least joint acceleration per paddle acceleration;
                                      # docs/control-and-simulation.md)
    handle_heading_deg: float = 45.0  # yaw: the handle's direction (face centre away from the clamp), from base +x
    g: float = G
    ball_radius: float = 0.020
    ball_drag: float = 0.131          # kd in a = -kd |v| v, 1/m: the drag the ball model assumes (the predictor's
                                      # fits, the mirror's flights and predicted rebounds, the launch speed the tilt
                                      # aims for); 0 = gravity alone (the fixed-g fits). 0.131 is the sim's ball
                                      # (Cd 0.47, 40 mm, 2.7 g); the real ball's drag is unmeasured
                                      # (docs/measurements-to-verify.md, "Ball drag"). In simulation: standard
                                      # drops 137 -> 147, and 89 -> 111 at the measured 55 ms camera latency
                                      # (docs/control-and-simulation.md, "Simulation levels")
    loop: LoopConfig = field(default_factory=LoopConfig)
    predictor: PredictorConfig = field(default_factory=PredictorConfig)
    mirror: MirrorConfig = field(default_factory=MirrorConfig)
    lateral: LateralConfig = field(default_factory=LateralConfig)
    shaper: ShaperConfig = field(default_factory=ShaperConfig)
    guard: GuardConfig = field(default_factory=GuardConfig)

    @property
    def dt(self):
        """Control period, s."""
        return 1.0 / self.loop.rate_hz

    @property
    def contact_height(self):
        """Ball-centre height when the ball touches the face at its nominal height (base frame z, m)."""
        return self.face_nominal[2] + self.ball_radius


# ---- simulated world ------------------------------------------------------------------------------------------------

@dataclass
class PhysicsConfig:
    dt: float = 0.0005                # physics step, s
    g: float = G
    ball_r: float = 0.020             # 40 mm ping-pong ball
    ball_mass: float = 0.0027
    cd: float = 0.47                  # drag coefficient; F = -1/2 rho Cd A |v| v
    rho: float = 1.2
    e_n: float = 0.85                 # normal restitution (placeholder until measured on the paddle)
    e_t: float = 0.8                  # tangential restitution, relative to the paddle
    paddle_radius: float = 0.075      # face radius, m
    paddle_rc: float | None = None    # None: flat face; else radius of the concave spherical cap, m
    cell: bool = False                # draw the cell's keep-out boxes (workspace_bounds/bounds.yaml); look only


@dataclass
class ArmResponseConfig:
    """How the simulated Lite 6 turns streamed joint targets into motion (bouncer/bounce/sim/command_path.py): dead
    time, then a critically damped filter, then the arm's own joint clamps. Fitted on the real arm with
    command_path.fit_from_log."""
    lag: float = 0.040                # total effective lag (dead time + filter group delay), s
    dead_share: float = 0.5           # share of `lag` that is pure dead time; the rest is the filter's 2 tau
    jitter: float = 0.002             # +/- uniform jitter on the dead time per control tick, s
    qd_max: list = field(default_factory=lambda: list(LITE6_QD_MAX))
    qdd_max: float = LITE6_QDD_MAX


@dataclass
class CameraConfig:
    rate: float = 120.0               # frames per second
    jitter: float = 0.001             # +/- uniform exposure-time jitter, s
    late_frac: float = 0.04           # share of frames missing
    alias_frac: float = 0.2           # share of time in stretches whose stamps are one frame late
    alias_stretch: float = 0.5        # mean length of an alias stretch, s
    noise: float = 0.00109            # per-axis Gaussian position noise, m (fitted from the taped take)
    latency: float = 0.025            # glass-to-glass latency before a frame reaches the controller, s
    dropout_window: float = 0.168     # frames hidden around each contact, total window, s
    calib_offset: list = field(default_factory=lambda: [0.0, 0.0, 0.0])      # tracker-to-base calibration error, m
    calib_rotvec_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # ... and rotation (axis x angle), deg


@dataclass
class DropConfig:
    dx: float = 0.0                   # release point offset from the nominal face centre, m
    dy: float = 0.0
    height: float = 0.25              # release height of the ball's bottom above the nominal face, m
    t_settle: float = 1.0             # the ball is held (visible) this long before the release, s
    tilt_bias_deg: list = field(default_factory=lambda: [0.0, 0.0])   # mount tilt error about x, y, degrees
    slip_deg_per_hit: float = 0.0     # grip slip: the face tips this much per impact, always the same way, degrees
    slip_sd_deg: float = 0.0          # ... plus a random tip per impact about either horizontal axis, sd degrees


@dataclass
class RunConfig:
    """One simulated episode."""
    duration: float = 10.0            # bouncing time after the release, s
    seed: int = 0
    control: ControlConfig = field(default_factory=ControlConfig)
    physics: PhysicsConfig = field(default_factory=PhysicsConfig)
    arm: ArmResponseConfig = field(default_factory=ArmResponseConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    drop: DropConfig = field(default_factory=DropConfig)

    def to_dict(self):
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, d):
        return dataclass_from_dict(cls, d)

    def save(self, path):
        Path(path).write_text(json.dumps(self.to_dict(), indent=1))

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text()))

    def copy(self):
        return RunConfig.from_dict(self.to_dict())


# ---- command line: --config, --set, --seed -------------------------------------------------------------------------

def add_config_args(ap):
    ap.add_argument("--config", help="start from this config.json (a RunConfig)")
    ap.add_argument("--set", action="append", default=[], metavar="PATH=VALUE",
                    help="override one RunConfig field, e.g. control.mirror.tau_lag=0.05 (repeatable)")
    ap.add_argument("--seed", type=int)


def config_from_args(a, presets=()):
    """The RunConfig the arguments describe: --config (or the defaults), --seed, then presets (overrides in the --set
    syntax, such as a simulation level's), then --set, which has the last word."""
    cfg = RunConfig.load(a.config) if a.config else RunConfig()
    if a.seed is not None:
        cfg.seed = a.seed
    apply_overrides(cfg, presets)
    return apply_overrides(cfg, a.set)
