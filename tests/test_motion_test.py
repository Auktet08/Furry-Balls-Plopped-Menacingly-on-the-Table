"""The scripted motion: eased at every segment boundary, and run through the loop's fixed schedule."""

import math

import numpy as np

from bouncer.bounce.config import ControlConfig
from bouncer.bounce.control.cycle_log import CycleLogger
from bouncer.bounce.tools.motion_test import PROBE_SEGMENTS, SEGMENTS, MotionTestLoop, script_pose, segment_report
from bouncer.geometry import make_pose
from tests.fakes import ManualClock, RecordingBackend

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


def test_the_default_script_stays_inside_the_datasheet_and_the_probe_goes_past_it():
    """Joint 2's acceleration per m/s^2 of vertical paddle acceleration is ~3.75 at the working pose: the default
    segments (bring-up, lag fit) peak at 2 cm x (2 pi 2.5 Hz)^2 = 4.9 m/s^2, ~18.5 rad/s^2; the probe's at 7.1 m/s^2,
    ~27 rad/s^2."""
    peak = {name: max(sg.dz * (2 * math.pi * sg.hz) ** 2 for sg in segs)
            for name, segs in (("default", SEGMENTS), ("probe", PROBE_SEGMENTS))}
    assert 3.75 * peak["default"] < 20.0 < 25.0 < 3.75 * peak["probe"]


def test_the_segment_report_splits_the_log_by_segment():
    """Through the loop with a perfect arm (q_actual = q_cmd): every segment reported, no tracking error, and the
    peak commanded joint acceleration rising with the frequency."""

    class PerfectArm(RecordingBackend):
        def send_pose_guarded(self, pose, dt):
            fb = super().send_pose_guarded(pose, dt)
            q = np.array([0.0, pose.z, 0.0, 0.0, 0.0, 0.0])   # a stand-in joint that follows the height
            return type(fb)(q, q.copy(), fb.guard_flags, 0)

    cfg = ControlConfig()
    logger = CycleLogger(None)
    loop = MotionTestLoop(cfg, PerfectArm(), ManualClock(), logger, segments=PROBE_SEGMENTS)
    loop.run(should_stop=lambda t: loop.finished)
    rows = segment_report(logger.arrays(), PROBE_SEGMENTS, lag=0.040)
    assert [r["segment"] for r in rows] == [sg.name for sg in PROBE_SEGMENTS]
    assert all(r["worst_error_deg"] == 0.0 for r in rows)
    assert rows[0]["peak_qdd"] == 0.0 and 0 < rows[1]["peak_qdd"] < rows[2]["peak_qdd"]
