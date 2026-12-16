"""The scripted motion: eased at every segment boundary, and run through the loop's fixed schedule."""

import math

import numpy as np

from sim.config import ControlConfig
from sim.geometry import make_pose
from sim.motion_test import SEGMENTS, MotionTestLoop, script_pose
from sim.tests.test_live import ManualClock, RecordingBackend

PARK = make_pose(0.0, 0.40, 0.25, 0.0, 0.0, math.radians(45))


def test_script_starts_and_ends_at_park_and_never_jumps():
    dt = 0.004
    total = sum(s.seconds for s in SEGMENTS)
    poses = [script_pose(t, PARK)[0] for t in np.arange(0, total, dt)]
    z = np.array([p.z for p in poses])
    pitch = np.array([p.pitch for p in poses])
    assert z[0] == PARK.z and abs(z[-1] - PARK.z) < 1e-4
    assert np.max(np.abs(np.diff(z))) < 0.02 * 2 * math.pi * 2.5 * dt * 1.01   # never faster than the 2.5 Hz sine
    assert np.max(np.abs(pitch)) <= math.radians(3.0) + 1e-12
    assert script_pose(total + 0.1, PARK) == (None, None)


def test_scale_shrinks_every_amplitude():
    z_full = max(abs(script_pose(t, PARK)[0].z - PARK.z) for t in np.arange(2, 8, 0.01))
    z_quarter = max(abs(script_pose(t, PARK, scale=0.25)[0].z - PARK.z) for t in np.arange(2, 8, 0.01))
    assert abs(z_quarter - 0.25 * z_full) < 1e-12


def test_loop_runs_the_script_and_shuts_down():
    backend = RecordingBackend()
    loop = MotionTestLoop(ControlConfig(), backend, ManualClock(), logger=None)
    result = loop.run(should_stop=lambda t: loop.finished)
    total = sum(s.seconds for s in SEGMENTS)
    assert result["ticks"] == int(round(total / ControlConfig().dt)) + 1
    assert backend.shutdowns == 1
