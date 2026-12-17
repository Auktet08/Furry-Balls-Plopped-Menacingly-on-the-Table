"""Process 2: the real-time control loop. Ball points in (UDP), guarded joint targets out (an arm backend), at a fixed
rate with no vision work on the loop.

    .venv/bin/python -m sim.live --backend sim --view             # ghost: real ball points, simulated arm drawn
    .venv/bin/python -m sim.live --backend lite6 --ip 192.168.1.x # the real Lite 6
    .venv-calib/bin/python -m sim.live_send live ...              # then the vision process (sim/live_send.py; its
                                                                  # venv has the camera stack)
    Options: --config/--set (a RunConfig), --seconds, --port, --log. Each run writes config.json, summary.json and
    cycles.npz under sim/results/<stamp>-live-<backend>/.

Every tick (ControlLoop.tick):
  1. drain every queued ball point into the predictor; a refit or a new bounce tells the mirror to blend; a new
     release (the first drop, or a re-drop after the ball was caught or knocked) starts a fresh rally: the mirror,
     the lateral controller and the apex commitment start over
  2. watchdog: no point for stale_track_s -> end the episode (reset predictor, mirror and lateral controller, run
     the garbage collector now) and ease the paddle back to its park pose
  3. active episode: once per bounce, at the flight's apex, commit alpha (mirror) and the xy/tilt targets (lateral);
     every tick, step the mirror (height) and the lateral controller (xy, tilt) and build the paddle pose
  4. shape the pose (sim/shaper.py: the corners rounded off so the joints follow in step; if enabled), send it
     through the backend's guard and log the cycle
Then wait for the next tick (fixed schedule: tick k is due at t0 + k dt, so lateness never accumulates).

The same loop runs simulated episodes (sim/world.py): there the ball source is the simulated camera and the clock's
wait_until steps the physics. Only the backend, the ball source and the clock differ between home and lab.

State ownership (each piece of state has exactly one writer):
    predictor   arc_points, arc, bounce_idx, releases     reset: rebound (points), break from the arc or stale
                                                          track (all but the release count)
    mirror      alpha, z_cmd, refit blend, contact hold   reset: new release, stale track
    lateral     xy/tilt targets and commands, integral    reset: new release, stale track
    shaper      the shaped pose and its rates             never (it starts from where the paddle is)
    backend     q_cmd, qd_cmd (guard), arm state          reset: start-up only
    this loop   episode flag, last point time, the bounce last committed, the releases seen, the park ease
"""

import argparse
import gc
import logging
import math
from pathlib import Path

import numpy as np

from sim.controller import LateralTiltController
from sim.cycle_log import CycleLogger, NullLogger
from sim.geometry import PaddlePose, make_pose, move_toward
from sim.mirror import MirrorLaw
from sim.predictor import BallPredictor
from sim.realtime import RealClock, raise_process_priority
from sim.shaper import PoseShaper


class ControlLoop:
    def __init__(self, cfg, backend, ball_source, clock, logger=None):
        """cfg: ControlConfig; backend: an ArmBackend; ball_source: drain(t) -> [BallPoint]; clock: now() and
        wait_until(t); logger: CycleLogger (None: nothing logged)."""
        self.cfg = cfg
        self.backend = backend
        self.ball_source = ball_source
        self.clock = clock
        self.logger = logger if logger is not None else NullLogger()
        self.dt = cfg.dt

        self.predictor = BallPredictor(cfg.predictor, cfg.contact_height, cfg.g)
        self.mirror = MirrorLaw(cfg.mirror, cfg.face_nominal[2])
        self.lateral = LateralTiltController(cfg.lateral, cfg.face_nominal[:2])

        self.yaw = math.radians(cfg.handle_heading_deg)
        # The backend leaves the arm at the nominal pose (its start move); between drops the paddle waits at the
        # park pose, at the mirror's start height (the nominal height, or below it: MirrorConfig.first_fall_from).
        self.start_pose = make_pose(*cfg.face_nominal, 0.0, 0.0, self.yaw)
        self.park_pose = self.start_pose.with_position([*cfg.face_nominal[:2], self.mirror.z_start])
        self.launch_speed = math.sqrt(2 * cfg.g * cfg.mirror.h_target)   # v_out for the reflection-law tilt

        self.episode_active = False
        self.t_last_point = -math.inf
        self.committed_bounce = None      # bounce_idx of the last apex commitment
        self.releases_seen = 0            # the predictor's release count as of the last rally start
        self.pose_cmd = self.start_pose   # what the controllers asked for last tick (before the shaper)
        self.shaper = PoseShaper(cfg.shaper, self.start_pose, self.dt) if cfg.shaper.enabled else None
        self.episodes = 0
        self.ticks = 0

    # -- one tick -------------------------------------------------------------------------------------------------
    def tick(self, t_tick):
        dt = self.dt

        # 1. Drain every queued ball point.
        points = self.ball_source.drain(t_tick)
        for t_cap, p_base in points:
            self.t_last_point = t_tick
            refit, new_bounce = self.predictor.ingest_point(t_cap, p_base)
            if self.predictor.releases != self.releases_seen:
                self._start_rally()                   # before the blend below, which is the new rally's first
            if refit or new_bounce:
                self.mirror.on_refit(t_tick)          # blend onto the new curve (a new bounce: the new rising arc)

        # 2. Watchdog: a stale track ends the episode and parks the paddle.
        if t_tick - self.t_last_point > self.cfg.loop.stale_track_s:
            if self.episode_active:
                self._end_episode()
            pose = self._ease_toward_park(dt)

        # 3. Active episode.
        else:
            if not self.episode_active:
                self._start_episode()
            pose = self._episode_pose(t_tick, dt)

        # 4. Shaped (the corners rounded off, so the joints can follow in step), guarded joint target, cycle log.
        self.pose_cmd = pose
        if self.shaper is not None:
            pose = self.shaper.step(pose)
        feedback = self.backend.send_pose_guarded(pose, dt)
        self.logger.record(t_tick, pose.as_array(), feedback.q_cmd, feedback.q_actual, feedback.guard_flags,
                           feedback.backend_code, self.predictor.bounce_idx if self.episode_active else -1,
                           self.mirror.alpha, len(points))
        self.ticks += 1
        return feedback

    def _episode_pose(self, t_tick, dt):
        flight = self.predictor.predict_flight()
        if flight is None:                            # fewer than min_points of a released ball so far
            return self._ease_toward_park(dt)

        # Slow loop: commit alpha, xy and tilt once per bounce, at the apex of that bounce's own arc.
        if (flight.bounce_idx == self.predictor.bounce_idx and self.committed_bounce != flight.bounce_idx
                and t_tick >= flight.t_apex):
            self.committed_bounce = flight.bounce_idx
            self.mirror.update_energy_gain(flight.apex_height)
            if flight.t_impact is not None:
                self.lateral.commit_at_apex(flight.bounce_idx, flight.p_impact, flight.v_impact, self.launch_speed)

        # Fast loop: vertical mirror, and the rate-limited xy and tilt.
        z_cmd = self.mirror.step(t_tick, dt, self.predictor)
        xy_cmd, tilt_cmd = self.lateral.step(t_tick, dt, flight.t_impact)
        return make_pose(xy_cmd[0], xy_cmd[1], z_cmd, tilt_cmd[0], tilt_cmd[1], self.yaw)

    def _start_episode(self):
        self.episode_active = True
        self.episodes += 1
        gc.disable()                                  # no collector pauses while the ball is in play

    def _start_rally(self):
        """A new release: nothing of an earlier rally may carry over (a caught ball keeps the track alive, so the
        episode never ended: without this the re-drop would start from the old rally's mirror state, xy/tilt
        commands and drift integral, and a catch before bounce 1's apex would skip the new bounce 0's commitment).
        The paddle has been easing to park while the ball was held, and the fresh mirror and lateral commands start
        from park."""
        self.releases_seen = self.predictor.releases
        self.committed_bounce = None
        self.mirror.reset()
        self.lateral.reset()

    def _end_episode(self):
        self.episode_active = False
        self.committed_bounce = None
        self.predictor.reset()
        self.mirror.reset()
        self.lateral.reset()
        gc.enable()
        gc.collect()                                  # a safe moment for the collector

    def _ease_toward_park(self, dt):
        """The current command moved toward the park pose at park_speed (position) and park_tilt_speed (tilt)."""
        lp = self.cfg.loop
        p = move_toward(self.pose_cmd.position, self.park_pose.position, lp.park_speed * dt)
        tilt = move_toward(self.pose_cmd.tilt, self.park_pose.tilt, math.radians(lp.park_tilt_speed_deg) * dt)
        return PaddlePose(float(p[0]), float(p[1]), float(p[2]), float(tilt[0]), float(tilt[1]), self.yaw)

    # -- the fixed-rate loop -----------------------------------------------------------------------------------------
    def run(self, duration=None, should_stop=None, on_tick=None):
        """Tick every control period until `duration` s have passed, should_stop(t) is true, or Ctrl+C. The backend
        is always shut down and the log always written, whatever ends the loop. on_tick(k, t) runs after each tick
        (the viewer). -> {"ticks" (run), "skipped" (missed whole periods), "late_s" (per tick lateness)}.

        A stall (the OS, the network) longer than a whole period skips the missed ticks instead of running them back
        to back: replayed ticks would stream several guarded steps within one period, faster than the guard's joint
        limits assume."""
        late = []
        t0 = self.clock.now()
        k = 0                                         # schedule index: tick k is due at t0 + k dt
        ticks = skipped = 0
        try:
            while duration is None or k * self.dt < duration:
                t_due = t0 + k * self.dt
                t_tick = self.clock.wait_until(t_due)
                missed = int((t_tick - t_due) // self.dt)
                if missed > 0:                        # this tick is a whole period or more late: catch up
                    skipped += missed
                    k += missed
                    t_due = t0 + k * self.dt
                late.append(t_tick - t_due)
                self.tick(t_tick)
                ticks += 1
                if on_tick is not None:
                    on_tick(k, t_tick)
                k += 1
                if should_stop is not None and should_stop(t_tick):
                    break
        except KeyboardInterrupt:
            pass
        finally:
            gc.enable()
            try:
                self.backend.shutdown()               # guaranteed stop on Ctrl+C or an exception
            finally:
                self.logger.flush()                   # the cycle log is written even if the stop is interrupted
        return {"ticks": ticks, "skipped": skipped, "late_s": np.asarray(late)}


# -- command line ------------------------------------------------------------------------------------------------------
VIEW_EVERY = 8                      # ticks between viewer frames (250 Hz / 8 ~ 31 fps)


def build_backend(kind, cfg, arm, q_start, ip=None):
    """The arm backend for `kind` ("sim": the command-path model; "lite6": the real arm, connected and parked at
    the start pose). cfg: RunConfig."""
    if kind == "sim":
        from sim.sim_backend import MuJoCoSimBackend
        return MuJoCoSimBackend(cfg.control, cfg.arm, arm, q_start, np.random.default_rng(cfg.seed))
    from sim.config import Lite6Config
    from sim.lite6_backend import Lite6Backend
    lite6_cfg = Lite6Config(ip=ip) if ip else Lite6Config()
    backend = Lite6Backend(cfg.control, lite6_cfg, arm, q_start)
    backend.connect()                 # enables the arm, sets payload and TCP, moves slowly to q_start, Mode 1
    return backend


def ghost_viewer(arm, backend, loop):
    """A MuJoCo passive viewer drawing the arm at its reported joint angles and the ball at its latest point.
    -> (on_tick callback, close function)."""
    import mujoco
    import mujoco.viewer
    m = arm.m
    d = mujoco.MjData(m)
    ball_adr = m.jnt_qposadr[m.body("ball").jntadr[0]]
    viewer = mujoco.viewer.launch_passive(m, d)

    def on_tick(k, t):
        if k % VIEW_EVERY or not viewer.is_running():
            return
        q = getattr(backend, "q_actual", None)
        d.qpos[arm.qadr] = q if q is not None else backend.guard.q_cmd
        if loop.predictor.arc_points:
            d.qpos[ball_adr:ball_adr + 3] = loop.predictor.arc_points[-1][1]
        mujoco.mj_kinematics(m, d)
        viewer.sync()

    return on_tick, viewer.close


def main(argv=None):
    from sim import scene
    from sim.ball_link import PORT, UdpBallSource
    from sim.run import add_config_args, config_from_args, new_result_dir, write_json

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--backend", choices=("sim", "lite6"), required=True)
    add_config_args(ap)               # --config (a RunConfig: its control, and for sim its arm response), --set, --seed
    ap.add_argument("--seconds", type=float, default=0.0, help="run time, s (0: until Ctrl+C)")
    ap.add_argument("--port", type=int, default=PORT, help=f"UDP port to listen on (default {PORT})")
    ap.add_argument("--bind", default="127.0.0.1",
                    help="address to listen on (default 127.0.0.1; 0.0.0.0 when the vision process sends from another "
                         "machine, or from Windows into WSL2 in NAT networking mode)")
    ap.add_argument("--ip", help="lite6: the arm's IP address (default: Lite6Config.ip)")
    ap.add_argument("--log", help="cycle log .npz (default: sim/results/<stamp>-live-<backend>/cycles.npz)")
    ap.add_argument("--view", action="store_true", help="sim: draw the ghost arm and the ball in the MuJoCo viewer")
    ap.add_argument("--yes", action="store_true", help="lite6: don't ask before the slow move to the start pose")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

    cfg = config_from_args(a)
    out = Path(a.log).parent if a.log else new_result_dir(f"live-{a.backend}")
    log_path = Path(a.log) if a.log else out / "cycles.npz"
    cfg.save(out / "config.json")

    arm = scene.Arm(scene.model_for(cfg.physics))
    q_start = scene.start_q(arm.m, cfg.control.face_nominal, cfg.control.handle_heading_deg)
    if a.backend == "lite6" and not a.yes:
        input("The arm will enable and move slowly to the start pose (J3 can travel up to ~260 deg). "
              "Hand on the e-stop, then press Enter (Ctrl+C to abort) ")
    source = UdpBallSource(port=a.port, host=a.bind)   # bound before the arm moves: a taken port fails here
    print(f"listening for ball points on udp://{a.bind}:{a.port}")
    backend, close_viewer = None, None
    try:                              # from here on, whatever happens, the arm is stopped (backend.shutdown)
        backend = build_backend(a.backend, cfg, arm, q_start, a.ip)
        print(f"process priority: {raise_process_priority()}")
        loop = ControlLoop(cfg.control, backend, source, RealClock(), CycleLogger(log_path))
        on_tick, close_viewer = ghost_viewer(arm, backend, loop) if a.view else (None, None)
        print(f"control loop at {cfg.control.loop.rate_hz:.0f} Hz on the {a.backend} backend; Ctrl+C to stop")
        stale = source.discard_pending()   # what queued during the start move is old: the predictor never sees it
        if stale:
            print(f"discarded {stale} ball point(s) that arrived during start-up")
        result = loop.run(duration=a.seconds or None, on_tick=on_tick)   # shuts the backend down, writes the log
    finally:
        if backend is not None:
            backend.shutdown()        # idempotent: a no-op after loop.run's own shutdown
        source.close()
        if close_viewer is not None:
            close_viewer()

    late_ms = 1000 * result["late_s"]
    report = {"backend": a.backend, "ticks": result["ticks"], "skipped_ticks": result["skipped"],
              "episodes": loop.episodes, **source.stats(),
              "late_ms": {"p50": float(np.percentile(late_ms, 50)), "p99": float(np.percentile(late_ms, 99)),
                          "max": float(late_ms.max())} if len(late_ms) else None}
    write_json(out / "summary.json", report)
    print(f"{report['ticks']} ticks ({result['skipped']} skipped after stalls), {report['episodes']} episodes, "
          f"{source.received} points ({source.lost} lost, {source.stale} too old, {source.refused} refused packets "
          f"of another link version)")
    if report["clock_offset_s"] is not None:
        print(f"vision clock -> control clock offset: {report['clock_offset_s']:+.6f} s")
    if report["late_ms"]:
        lm = report["late_ms"]
        print(f"tick lateness ms: p50 {lm['p50']:.2f}  p99 {lm['p99']:.2f}  max {lm['max']:.2f}")
    print(f"cycle log: {log_path}")


if __name__ == "__main__":
    main()
