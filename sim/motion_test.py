"""Scripted paddle motion, no ball: for the first motions of the real arm and for fitting its lag (sim/fit_lag.py).

    .venv/bin/python -m sim.motion_test --backend sim                      # rehearse at home (simulated arm)
    .venv/bin/python -m sim.motion_test --backend lite6 --ip <arm ip>      # the real arm (hand on the e-stop)
    .venv/bin/python -m sim.fit_lag sim/results/<stamp>-motion-lite6/cycles.npz

The paddle starts at the park pose and runs the SEGMENTS below, each eased in and out (no jump at either end):
vertical sines of growing frequency, then a small tilt sine. The poses go through the same pieces as a bouncing run
(the target shaper if enabled, then the backend's guard), on the same fixed-rate loop (ControlLoop.run: its fixed
schedule, stall skipping, and the guaranteed shutdown). Every tick is logged (cycles.npz: q_cmd and q_actual for the
lag fit, guard flags).

Peak paddle accelerations: 2 cm at 1 Hz is 0.8 m/s^2, at 2 Hz 3.2, at 2.5 Hz 4.9 m/s^2: the shaper's vertical
limit, as hard as the paddle moves when bouncing. At the working pose that asks up to ~24 rad/s^2 of joint 2, above
the datasheet's 20 (the guard then holds it to control.guard.qdd_max). Whether the controller accepts it without a
C-code trip, and how closely q_actual follows, decides control.guard.qdd_max for bouncing (sim/README.md, "Results").
--scale shrinks every amplitude (start with 0.25 on the arm).
"""

import argparse
import logging
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.cycle_log import CycleLogger
from sim.geometry import make_pose
from sim.live import ControlLoop, build_backend
from sim.realtime import RealClock, raise_process_priority


@dataclass(frozen=True)
class Segment:
    name: str
    seconds: float
    dz: float = 0.0                   # vertical amplitude, m
    tilt_deg: float = 0.0             # pitch amplitude (about base y), degrees
    hz: float = 1.0


SEGMENTS = (
    Segment("hold", 2.0),
    Segment("z 2 cm 0.5 Hz", 6.0, dz=0.02, hz=0.5),
    Segment("z 2 cm 1 Hz", 6.0, dz=0.02, hz=1.0),
    Segment("z 2 cm 2 Hz", 6.0, dz=0.02, hz=2.0),
    Segment("z 2 cm 2.5 Hz", 6.0, dz=0.02, hz=2.5),
    Segment("tilt 3 deg 0.5 Hz", 6.0, tilt_deg=3.0, hz=0.5),
    Segment("hold", 2.0),
)
EASE_S = 1.0                          # each segment's amplitude ramps up and down over this long


def script_pose(t, park, segments=SEGMENTS, scale=1.0):
    """The scripted pose at t s from the start: the park pose plus the running segment's eased sine.
    -> (PaddlePose, segment name), or (None, None) after the last segment."""
    t0 = 0.0
    for seg in segments:
        if t < t0 + seg.seconds:
            s = t - t0
            ease = min(1.0, s / EASE_S, (seg.seconds - s) / EASE_S)
            ease = 0.5 - 0.5 * math.cos(math.pi * max(0.0, ease))          # smooth 0 -> 1 -> 0
            wave = scale * ease * math.sin(2 * math.pi * seg.hz * s)
            return make_pose(park.x, park.y, park.z + seg.dz * wave, park.roll,
                             park.pitch + math.radians(seg.tilt_deg) * wave, park.yaw), seg.name
        t0 += seg.seconds
    return None, None


class MotionTestLoop(ControlLoop):
    """ControlLoop's fixed-rate run(), with the scripted pose in place of the ball and the controllers."""

    def __init__(self, cfg, backend, clock, logger, scale=1.0):
        super().__init__(cfg, backend, ball_source=None, clock=clock, logger=logger)
        self.scale = scale
        self.t_start = None
        self.segment = None
        self.finished = False

    def tick(self, t_tick):
        if self.t_start is None:
            self.t_start = t_tick
        pose, name = script_pose(t_tick - self.t_start, self.park_pose, scale=self.scale)
        if pose is None:
            self.finished = True
            pose = self.park_pose
        if name != self.segment and name is not None:
            self.segment = name
            print(f"  {t_tick - self.t_start:5.1f} s  {name}", flush=True)
        self.pose_cmd = pose
        if self.shaper is not None:
            pose = self.shaper.step(pose)
        feedback = self.backend.send_pose_guarded(pose, self.dt)
        self.logger.record(t_tick, pose.as_array(), feedback.q_cmd, feedback.q_actual, feedback.guard_flags,
                           feedback.backend_code, -1, 0.0, 0)
        self.ticks += 1
        return feedback


def main(argv=None):
    from sim import scene
    from sim.run import add_config_args, config_from_args, new_result_dir, write_json

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--backend", choices=("sim", "lite6"), required=True)
    add_config_args(ap)
    ap.add_argument("--ip", help="lite6: the arm's IP address (default: Lite6Config.ip)")
    ap.add_argument("--scale", type=float, default=1.0, help="scale every amplitude (start with 0.25 on the arm)")
    ap.add_argument("--yes", action="store_true", help="lite6: don't ask before moving")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    if not 0 < a.scale <= 1:
        ap.error("--scale must be in (0, 1]")

    cfg = config_from_args(a)
    out = new_result_dir(f"motion-{a.backend}")
    cfg.save(out / "config.json")
    arm = scene.Arm(scene.model_for(cfg.physics))
    q_start = scene.start_q(arm.m, cfg.control.face_nominal, cfg.control.handle_heading_deg)
    total = sum(s.seconds for s in SEGMENTS)
    if a.backend == "lite6" and not a.yes:
        input(f"The arm will move to the start pose, then run {total:.0f} s of scripted motion at scale "
              f"{a.scale}. Hand on the e-stop, then press Enter (Ctrl+C to abort) ")
    backend = None
    try:
        backend = build_backend(a.backend, cfg, arm, q_start, a.ip)
        print(f"process priority: {raise_process_priority()}")
        loop = MotionTestLoop(cfg.control, backend, RealClock(), CycleLogger(out / "cycles.npz"), a.scale)
        result = loop.run(should_stop=lambda t: loop.finished)
    finally:
        if backend is not None:
            backend.shutdown()
    flags = np.load(out / "cycles.npz")["guard_flags"]
    report = {"backend": a.backend, "scale": a.scale, "ticks": result["ticks"], "skipped_ticks": result["skipped"],
              "guard_ticks": int(np.count_nonzero(flags)),
              "late_ms_p99": float(np.percentile(1000 * result["late_s"], 99))}
    write_json(out / "summary.json", report)
    print(f"{result['ticks']} ticks ({result['skipped']} skipped), guard acted on {report['guard_ticks']}, "
          f"tick lateness p99 {report['late_ms_p99']:.2f} ms")
    print(f"next: .venv/bin/python -m sim.fit_lag {Path(out) / 'cycles.npz'}")


if __name__ == "__main__":
    main()
