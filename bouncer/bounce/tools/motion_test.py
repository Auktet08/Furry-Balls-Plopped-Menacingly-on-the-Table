"""Scripted paddle motion, no ball: for the first motions of the real arm and for fitting its lag
(bouncer/bounce/tools/fit_lag.py).

    .venv/bin/python -m bouncer motion-test --backend sim                      # rehearse at home (simulated arm)
    .venv/bin/python -m bouncer motion-test --backend lite6 --ip <arm ip>      # the real arm (hand on the e-stop)
    .venv/bin/python -m bouncer fit-lag results/<stamp>-motion-lite6/cycles.npz
    .venv/bin/python -m bouncer motion-test --backend lite6 --ip <arm ip> --probe --set control.guard.qdd_max=25

The paddle starts at the nominal pose (where the start move leaves the arm) and runs the SEGMENTS below, each eased
in and out (no jump at either end): vertical sines of growing frequency, then a small tilt sine. The poses go
through the same pieces as a bouncing run (the target shaper if enabled, then the backend's guard), on the same
fixed-rate loop (ControlLoop.run: its fixed schedule, stall skipping, and the guaranteed shutdown). Every tick is
logged (cycles.npz: q_cmd and q_actual for the lag fit, guard flags).

SEGMENTS (the default, for first motions and the lag fit): 2 cm at 1 Hz is 0.8 m/s^2 of paddle acceleration, at
2 Hz 3.2, at 2.5 Hz 4.9 (the shaper's vertical limit). At the working pose a vertical stroke asks ~3.75 rad/s^2 of
joints 2 and 6 per m/s^2, so even 2.5 Hz (~18.5 rad/s^2) stays inside the datasheet's 20.

PROBE_SEGMENTS (--probe): how much joint acceleration the real arm follows in Mode 1. 2 cm at 2.75 Hz asks ~22
rad/s^2 of joints 2 and 6, at 3 Hz ~27. Bouncing asks up to ~24 of joint 2 and the pass rate in sim climbs with the
limit (141/200 at 20, 169 at 22, 190 at 25, 196 at 30), so this measurement sets control.guard.qdd_max. The probe
lifts the shaper's vertical limit to PROBE_ACC_Z for its own run, so the guard's qdd_max is what holds the joints
back: run it with --set control.guard.qdd_max=<the limit to try>. Watch for C-codes, and read the per-segment report:
peak joint acceleration commanded, and the worst tracking error against what the arm's lag alone explains (lag x
joint speed; arm.lag, 40 ms unless set from fit_lag). A ratio well above 1 at a segment means the arm did not follow.
An arm clamping at the limit doesn't swing on every run (on the simulated arm: two runs in three), so run the probe
three times at each value.

--scale shrinks every amplitude, and so every acceleration (start with 0.25 on the arm). The segment number is
logged in cycles.npz's bounce_idx column.
"""

import argparse
import logging
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from bouncer.bounce.control.cycle_log import CycleLogger
from bouncer.bounce.control.live import build_backend
from bouncer.bounce.control.loop import ControlLoop
from bouncer.bounce.control.realtime import RealClock, raise_process_priority
from bouncer.geometry import make_pose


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
PROBE_SEGMENTS = (
    Segment("hold", 2.0),
    Segment("z 2 cm 2.75 Hz (~22 rad/s^2)", 6.0, dz=0.02, hz=2.75),
    Segment("z 2 cm 3 Hz (~27 rad/s^2)", 6.0, dz=0.02, hz=3.0),
    Segment("hold", 2.0),
)
PROBE_ACC_Z = 8.0                     # m/s^2: the shaper's vertical limit during --probe (3 Hz x 2 cm needs 7.1)
EASE_S = 1.0                          # each segment's amplitude ramps up and down over this long


def script_pose(t, park, segments=SEGMENTS, scale=1.0):
    """The scripted pose at t s from the start: `park` (the centre pose) plus the running segment's eased sine.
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

    def __init__(self, cfg, backend, clock, logger, scale=1.0, segments=SEGMENTS):
        super().__init__(cfg, backend, ball_source=None, clock=clock, logger=logger)
        self.scale = scale
        self.segments = segments
        self.t_start = None
        self.segment = None
        self.segment_idx = -1             # index into segments of the running one (logged as bounce_idx)
        self.finished = False

    def tick(self, t_tick):
        if self.t_start is None:
            self.t_start = t_tick
        pose, name = script_pose(t_tick - self.t_start, self.start_pose, self.segments, self.scale)
        if pose is None:
            self.finished = True
            pose = self.start_pose
        if name != self.segment and name is not None:     # (no two neighbouring segments share a name)
            self.segment = name
            self.segment_idx += 1
            print(f"  {t_tick - self.t_start:5.1f} s  {name}", flush=True)
        self.pose_cmd = pose
        if self.shaper is not None:
            pose = self.shaper.step(pose)
        feedback = self.backend.send_pose_guarded(pose, self.dt)
        self.logger.record(t_tick, pose.as_array(), feedback.q_cmd, feedback.q_actual, feedback.guard_flags,
                           feedback.backend_code, self.segment_idx, 0.0, 0)
        self.ticks += 1
        return feedback


def segment_report(log, segments, lag):
    """Per segment of a motion-test cycle log (the dict of arrays cycles.npz holds): the peak joint acceleration
    commanded (rad/s^2, any joint), ticks the guard's acceleration clamp acted, and the worst tracking error
    |q_cmd - q_actual| (deg) beside the share the arm's lag alone explains (lag x joint speed). -> list of dicts."""
    from bouncer.robot.guard import GuardFlag
    t, q_cmd, q_act = log["t"], log["q_cmd"], log["q_actual"]
    seg, flags = log["bounce_idx"].astype(int), log["guard_flags"].astype(int)
    dt = np.median(np.diff(t))
    qd = np.gradient(q_cmd, t, axis=0)
    qdd = np.vstack([np.zeros((1, 6)), np.diff(q_cmd, 2, axis=0) / dt ** 2, np.zeros((1, 6))])
    rows = []
    for i, s in enumerate(segments):
        m = seg == i
        if not np.any(m):
            continue
        err = np.degrees(np.nanmax(np.abs(q_cmd[m] - q_act[m]), axis=1))
        lag_err = np.degrees(lag * np.max(np.abs(qd[m]), axis=1))
        rows.append({"segment": s.name, "peak_qdd": float(np.max(np.abs(qdd[m]))),
                     "accel_clamped_ticks": int(np.count_nonzero(flags[m] & GuardFlag.ACCEL_CLAMPED)),
                     "worst_error_deg": float(np.nanmax(err)) if np.any(np.isfinite(err)) else None,
                     "lag_explains_deg": float(np.max(lag_err))})
    return rows


def main(argv=None):
    from bouncer import scene
    from bouncer.bounce.config import add_config_args, config_from_args
    from bouncer.results import new_result_dir, write_json

    ap = argparse.ArgumentParser(prog="bouncer motion-test", description=__doc__.split("\n\n")[0])
    ap.add_argument("--backend", choices=("sim", "lite6"), required=True)
    add_config_args(ap)
    ap.add_argument("--ip", help="lite6: the arm's IP address (default: Lite6Config.ip)")
    ap.add_argument("--scale", type=float, default=1.0, help="scale every amplitude (start with 0.25 on the arm)")
    ap.add_argument("--probe", action="store_true", help="run PROBE_SEGMENTS (how much joint acceleration the arm "
                    "follows) with the shaper's vertical limit lifted; set control.guard.qdd_max to the limit to try")
    ap.add_argument("--yes", action="store_true", help="lite6: don't ask before moving")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    if not 0 < a.scale <= 1:
        ap.error("--scale must be in (0, 1]")

    cfg = config_from_args(a)
    segments = PROBE_SEGMENTS if a.probe else SEGMENTS
    if a.probe:
        cfg.control.shaper.acc_z = max(cfg.control.shaper.acc_z, PROBE_ACC_Z)
        print(f"probe: shaper vertical limit {cfg.control.shaper.acc_z} m/s^2, guard joint acceleration limit "
              f"{cfg.control.guard.qdd_max} rad/s^2")
    out = new_result_dir(f"motion-{a.backend}")
    cfg.save(out / "config.json")
    arm = scene.Arm(scene.model_for(cfg.physics))
    q_start = scene.start_q(arm.m, cfg.control.face_nominal, cfg.control.handle_heading_deg)
    total = sum(s.seconds for s in segments)
    if a.backend == "lite6" and not a.yes:
        input(f"The arm will move to the start pose, then run {total:.0f} s of scripted motion at scale "
              f"{a.scale}. Hand on the e-stop, then press Enter (Ctrl+C to abort) ")
    backend = None
    try:
        backend = build_backend(a.backend, cfg, arm, q_start, a.ip)
        print(f"process priority: {raise_process_priority()}")
        loop = MotionTestLoop(cfg.control, backend, RealClock(), CycleLogger(out / "cycles.npz"), a.scale, segments)
        result = loop.run(should_stop=lambda t: loop.finished)
    finally:
        if backend is not None:
            backend.shutdown()
    log = dict(np.load(out / "cycles.npz"))
    segment_rows = segment_report(log, segments, cfg.arm.lag)
    report = {"backend": a.backend, "scale": a.scale, "probe": a.probe, "ticks": result["ticks"],
              "skipped_ticks": result["skipped"], "guard_ticks": int(np.count_nonzero(log["guard_flags"])),
              "late_ms_p99": float(np.percentile(1000 * result["late_s"], 99)), "segments": segment_rows}
    write_json(out / "summary.json", report)
    print(f"{result['ticks']} ticks ({result['skipped']} skipped), guard acted on {report['guard_ticks']}, "
          f"tick lateness p99 {report['late_ms_p99']:.2f} ms")
    print(f"per segment (lag {1000 * cfg.arm.lag:.0f} ms):  peak joint accel  | accel-clamped ticks | "
          f"worst error vs lag alone")
    for r in segment_rows:
        worst = "n/a" if r["worst_error_deg"] is None else f"{r['worst_error_deg']:.2f}"
        print(f"  {r['segment']:30s} {r['peak_qdd']:6.1f} rad/s^2 | {r['accel_clamped_ticks']:5d} | "
              f"{worst} deg vs {r['lag_explains_deg']:.2f} deg")
    print(f"next: .venv/bin/python -m bouncer fit-lag {Path(out) / 'cycles.npz'}")


if __name__ == "__main__":
    main()
