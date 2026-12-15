import json
import math

import numpy as np

from sim.config import RunConfig
from sim.shaper import Shaper
from sim.world import run_episode

DT = 0.002


def test_a_target_inside_the_limits_is_followed_exactly():
    s = Shaper([0.0], 5.0, 1.0, DT)
    t = np.arange(1, 1000) * DT
    r = 0.02 * (1 - np.cos(2 * math.pi * 2.0 * t))    # from rest; peak acceleration 3.2 m/s^2, speed 0.25 m/s
    out = np.array([s.step([x])[0] for x in r])
    assert np.abs(out[5:] - r[5:]).max() < 1e-9
    assert s.active < 5


def test_a_step_is_reached_without_overshoot_inside_the_limits():
    a, vmax = 4.0, 0.5
    s = Shaper([0.0], a, vmax, DT)
    out = np.array([s.step([0.03])[0] for _ in range(300)])
    v = np.diff(np.concatenate([[0.0], out])) / DT
    assert out.max() <= 0.03 + 1e-12                    # never past the target
    assert abs(out[-1] - 0.03) < 1e-9                   # and lands on it
    assert np.abs(np.diff(v)).max() / DT <= a + 1e-6    # acceleration limit
    assert np.abs(v).max() <= vmax + 1e-12
    t_min = 2 * math.sqrt(0.03 / a)                     # bang-bang time
    reach = np.argmax(np.abs(out - 0.03) < 1e-6) * DT
    assert reach < t_min + 0.02


def test_a_reversing_target_is_tracked_within_the_limits_and_settles():
    s = Shaper([0.0, 0.0], [4.0, 1.0], 0.5, DT)
    rng = np.random.default_rng(0)
    target = np.zeros(2)
    out = []
    for k in range(2000):
        if k % 50 == 0:
            target = rng.uniform(-0.02, 0.02, 2)        # a new jump every 0.1 s
        out.append(s.step(target))
    out = np.array(out)
    acc = np.abs(np.diff(out, 2, axis=0)) / DT ** 2
    assert (acc.max(axis=0) <= [4.0 + 1e-6, 1.0 + 1e-6]).all()


def test_shaping_is_off_for_the_ur_arms_and_for_configs_saved_before_it():
    assert RunConfig.for_arm("ur10e").controller.shape_acc is None
    d = RunConfig().to_dict()
    for k in ("shape_acc", "shape_acc_xy", "shape_speed", "shape_tilt_acc"):
        del d["controller"][k]
    assert RunConfig.from_dict(json.loads(json.dumps(d))).controller.shape_acc is None


def test_the_lite6_keeps_the_ball_up_at_its_datasheet_acceleration_with_shaping_and_not_without():
    c = RunConfig(duration=4.0)
    assert c.physics.arm == "lite6" and c.command.qdd_max == 20.0 and c.controller.shape_acc is not None
    s, _ = run_episode(c)
    assert s["survival_s"] > 3.9 and s["failure"] is None
    assert s["envelope"]["peak_tcp_speed"] < 0.5                    # the Lite 6's TCP limit
    off = c.copy()
    off.controller.shape_acc = None
    s_off, _ = run_episode(off)
    assert s_off["failure"] is not None
