"""Settings every task shares, and the machinery each task's settings use.

  GuardConfig     the safety guard every arm backend applies (bouncer/robot/guard.py)
  Lite6Config     connecting to the real arm (bouncer/robot/lite6.py)
  machinery       a strict JSON round-trip for any settings dataclass (unknown keys are an error), and --set overrides

A task's own settings live in the task: bounce's in bouncer/bounce/config.py.

Units: metres, seconds, radians, unless a field name says otherwise (`_deg`, `_hz`, `_s`).
Frame: the Lite 6 base frame (z up, against gravity), the frame workspace_bounds/bounds.yaml uses.
"""

import dataclasses
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

G = 9.81

# Lite 6 joint limits we stream inside (datasheet: 180 deg/s on every joint, 1145 deg/s^2 joint acceleration).
LITE6_QD_MAX = [math.pi] * 6          # rad/s
LITE6_QDD_MAX = 20.0                  # rad/s^2


# ---- the arm --------------------------------------------------------------------------------------------------------

@dataclass
class GuardConfig:
    """The safety guard every arm backend applies before streaming a joint target (bouncer/robot/guard.py)."""
    box_half_xy: float = 0.10         # the face centre stays within this of the nominal point, per axis, m
    box_below: float = 0.15           # ... and between this far below the nominal height ...
    box_above: float = 0.10           # ... and this far above it, m
    tilt_max_deg: float = 10.0        # face tilt clamp (a backstop behind the lateral controller's own)
    qd_max: list = field(default_factory=lambda: list(LITE6_QD_MAX))     # joint speed clamp, rad/s
    qdd_max: float = LITE6_QDD_MAX    # joint acceleration clamp, rad/s^2. The datasheet's 20 binds on joint 2 when
                                      # bouncing: 141/200 pass in sim at 20, 169 at 22, 190 at 25, 196 at 30 (with
                                      # the simulated arm able to do the same). Raise it only to what the real arm
                                      # follows in bouncer.bounce.tools.motion_test's probe segments
                                      # (docs/lab-bringup-lite6.md, 3): never above the arm's own limit
    joint_limiter: str = "braking_acc"   # how the clamps act (bouncer/robot/guard.py limit_joint_step):
                                      # "braking_acc" (never closes faster than it can stop, counting the target's
                                      # own acceleration) | "braking" (the same, assuming the target holds its
                                      # speed) | "rate" (a plain rate limiter, the design notes)
    brake_floor: float = 0.05         # "braking_acc": braking never counted below this share of qdd_max (0.01: 125
                                      # passes, 0.05 and 0.1: 121, 0.2: 115, 0.5: 108, measured before the apex-pose
                                      # first fall; the middle of the flat part)
    wrist_singular_margin_deg: float = 8.0   # joint 5 at least this far from 0 (wrist singularity)
    joint_limit_margin_deg: float = 2.0      # every joint at least this far inside its range
    reach_margin: float = 0.0         # wrist centre at least this far inside the reach rule (scene.ARM), m
    ik_iterations: int = 10           # damped-least-squares iterations per tick (seeded from the last target)
    ik_tolerance: float = 1e-4        # IK residual that still counts as solved (m, and rad)


@dataclass
class Lite6Config:
    """Connecting to the real arm (bouncer/robot/lite6.py)."""
    ip: str = "192.168.1.185"         # the arm's control box (UFACTORY's factory default; set the lab's)
    start_speed_deg_s: float = 15.0   # joint speed of the slow Mode 0 move to the start pose
    start_tolerance_deg: float = 0.5  # every joint within this of the start pose before streaming begins
    payload_kg: float = 0.25          # clamp + paddle (scene.PAYLOAD); set_tcp_load
    payload_com_mm: list = field(default_factory=lambda: [0.0, 0.0, 120.0])   # its centre of mass, flange frame
    set_tcp_offset: bool = True       # make the arm's own TCP the paddle face centre (from the MuJoCo model)
    max_consecutive_errors: int = 5   # streaming stops (shutdown) after this many non-zero SDK codes in a row


# ---- machinery ------------------------------------------------------------------------------------------------------

def check_choice(cfg, field_name, choices):
    """Raise ValueError unless cfg.<field_name> is one of choices (a misspelt or retired option, say "in_step" from
    an old config.json, would otherwise quietly run as some other mode)."""
    value = getattr(cfg, field_name)
    if value not in choices:
        raise ValueError(f"{type(cfg).__name__}.{field_name} = {value!r}: expected one of {', '.join(choices)}")


def save_config(cfg, path):
    """Write any settings dataclass as JSON."""
    Path(path).write_text(json.dumps(dataclasses.asdict(cfg), indent=1))


def load_config(cls, path):
    """Read a dataclass of type `cls` from JSON written by save_config."""
    return dataclass_from_dict(cls, json.loads(Path(path).read_text()))


def dataclass_from_dict(cls, d):
    """Build dataclass `cls` from a dict, recursing into nested dataclasses. Unknown keys are an error (a typo in a
    hand-edited config should not be silently ignored); missing keys take the defaults."""
    names = {f.name: f for f in dataclasses.fields(cls)}
    unknown = set(d) - set(names)
    if unknown:
        raise ValueError(f"{cls.__name__}: unknown fields {sorted(unknown)}")
    kw = {}
    for name, v in d.items():
        ftype = names[name].type
        kw[name] = dataclass_from_dict(ftype, v) if dataclasses.is_dataclass(ftype) and isinstance(v, dict) else v
    return cls(**kw)


# ---- --set overrides ------------------------------------------------------------------------------------------------

def apply_overrides(cfg, assignments):
    """Set fields of a settings dataclass by dotted path, e.g. for bounce's RunConfig ["control.mirror.tau_lag=0.05",
    "physics.e_n=0.8"]. Values are parsed as JSON where possible (else kept as strings). Unknown paths are an error."""
    for item in assignments or []:
        path, _, text = item.partition("=")
        if not text:
            raise ValueError(f"--set {item!r}: expected path=value")
        try:
            value = json.loads(text)
        except json.JSONDecodeError:
            value = text
        *parents, name = path.split(".")
        obj = cfg
        for p in parents:
            obj = getattr(obj, p)
        if not hasattr(obj, name):
            raise ValueError(f"--set {item!r}: {type(obj).__name__} has no field {name!r}")
        setattr(obj, name, value)
    return cfg
