"""The control process's real-time loop: ball points in, guarded joint targets out (an arm backend), at a fixed rate
with no vision work on the loop. The command line that runs it on the real arm or the ghost is
bouncer/bounce/control/live.py.

Every tick (ControlLoop.tick):
  1. drain every queued ball point into the predictor; a refit or a new bounce tells the mirror to blend; a new
     release (the first drop, or a re-drop after the ball was caught or knocked) starts a fresh rally: the mirror,
     the lateral controller and the apex commitment start over
  2. watchdog: no point for stale_track_s -> end the episode (reset predictor, mirror and lateral controller, run
     the garbage collector now) and ease the paddle back to its park pose
  3. active episode: once per bounce, at the flight's apex, commit alpha (mirror) and the xy/tilt targets (lateral);
     every tick, step the mirror (height) and the lateral controller (xy, tilt) and build the paddle pose
  4. shape the pose (bouncer/bounce/control/shaper.py: the corners rounded off so the joints follow in step; if
     enabled), send it through the backend's guard and log the cycle
Then wait for the next tick (fixed schedule: tick k is due at t0 + k dt, so lateness never accumulates).

The same loop runs simulated episodes (bouncer/bounce/sim/world.py): there the ball source is the simulated camera and
the clock's wait_until steps the physics. Only the backend, the ball source and the clock differ between home and lab.

State ownership (each piece of state has exactly one writer):
    predictor   arc_points, arc, bounce_idx, releases     reset: rebound (points), break from the arc or stale
                                                          track (all but the release count)
    mirror      alpha, z_cmd, refit blend, contact hold   reset: new release, stale track
    lateral     xy/tilt targets and commands, integral    reset: new release, stale track
    shaper      the shaped pose and its rates             never (it starts from where the paddle is)
    backend     q_cmd, qd_cmd (guard), arm state          reset: start-up only
    this loop   episode flag, last point time, the bounce last committed, the releases seen, the park ease
"""

import gc
import math

import numpy as np

from bouncer.bounce.control.ballistics import launch_speed
from bouncer.bounce.control.cycle_log import NullLogger
from bouncer.bounce.control.lateral import LateralTiltController
from bouncer.bounce.control.mirror import MirrorLaw
from bouncer.bounce.control.predictor import BallPredictor
from bouncer.bounce.control.shaper import PoseShaper
from bouncer.geometry import PaddlePose, make_pose, move_toward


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

        self.predictor = BallPredictor(cfg.predictor, cfg.contact_height, cfg.g, cfg.ball_drag)
        self.mirror = MirrorLaw(cfg.mirror, cfg.face_nominal[2])
        self.lateral = LateralTiltController(cfg.lateral, cfg.face_nominal[:2])

        self.yaw = math.radians(cfg.handle_heading_deg)
        # The backend leaves the arm at the nominal pose (its start move); between drops the paddle waits at the
        # park pose, at the mirror's start height (the nominal height, or below it: MirrorConfig.first_fall_from).
        self.start_pose = make_pose(*cfg.face_nominal, 0.0, 0.0, self.yaw)
        self.park_pose = self.start_pose.with_position([*cfg.face_nominal[:2], self.mirror.z_start])
        # v_out for the reflection-law tilt: the launch speed that reaches the target apex under the ball model
        self.launch_speed = launch_speed(cfg.mirror.h_target, cfg.g, cfg.ball_drag)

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
