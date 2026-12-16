"""Process 2: the real-time control loop. Ball points in (UDP), guarded joint targets out (an arm backend), at a fixed
rate with no vision work on the loop.

    .venv/bin/python -m sim.live --backend sim                    # ghost: real ball points, simulated arm
    .venv/bin/python -m sim.live --backend lite6 --ip 192.168.1.x # the real Lite 6
    .venv/bin/python -m sim.live_send live ...                    # then start the vision process (sim/live_send.py)

Every tick (ControlLoop.tick):
  1. drain every queued ball point into the predictor; a refit or a new bounce tells the mirror to blend
  2. watchdog: no point for stale_track_s -> end the episode (reset predictor, mirror and lateral controller, run
     the garbage collector now) and ease the paddle back to its park pose
  3. active episode: once per bounce, at the flight's apex, commit alpha (mirror) and the xy/tilt targets (lateral);
     every tick, step the mirror (height) and the lateral controller (xy, tilt) and build the paddle pose
  4. send the pose through the backend's guard and log the cycle
Then wait for the next tick (fixed schedule: tick k is due at t0 + k dt, so lateness never accumulates).

The same loop runs simulated episodes (sim/world.py): there the ball source is the simulated camera and the clock's
wait_until steps the physics. Only the backend, the ball source and the clock differ between home and lab.

State ownership (each piece of state has exactly one writer):
    predictor   arc_points, arc, bounce_idx               reset: rebound (points), stale track (all)
    mirror      alpha, z_cmd, refit blend, contact hold   reset: stale track
    lateral     xy/tilt targets and commands, integral    reset: stale track
    backend     q_cmd, qd_cmd (guard), arm state          reset: start-up only
    this loop   episode flag, last point time, the bounce last committed, the park ease
"""

import argparse
import gc
import math
from pathlib import Path

import numpy as np

from sim.config import ControlConfig, load_config
from sim.controller import LateralTiltController
from sim.cycle_log import CycleLogger, NullLogger
from sim.geometry import PaddlePose, make_pose, move_toward
from sim.mirror import MirrorLaw
from sim.predictor import BallPredictor
from sim.realtime import RealClock, raise_process_priority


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
        self.park_pose = make_pose(*cfg.face_nominal, 0.0, 0.0, self.yaw)
        self.launch_speed = math.sqrt(2 * cfg.g * cfg.mirror.h_target)   # v_out for the reflection-law tilt

        self.episode_active = False
        self.t_last_point = -math.inf
        self.committed_bounce = None      # bounce_idx of the last apex commitment
        self.pose_cmd = self.park_pose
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

        # 4. Guarded joint target, and the cycle log.
        feedback = self.backend.send_pose_guarded(pose, dt)
        self.pose_cmd = pose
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
        (the viewer). -> {"ticks", "late_s" (per tick lateness)}."""
        late = []
        t0 = self.clock.now()
        k = 0
        try:
            while duration is None or k * self.dt < duration:
                t_due = t0 + k * self.dt
                t_tick = self.clock.wait_until(t_due)
                late.append(t_tick - t_due)
                self.tick(t_tick)
                if on_tick is not None:
                    on_tick(k, t_tick)
                k += 1
                if should_stop is not None and should_stop(t_tick):
                    break
        except KeyboardInterrupt:
            pass
        finally:
            gc.enable()
            self.backend.shutdown()                   # guaranteed stop on Ctrl+C or an exception
            self.logger.flush()
        return {"ticks": k, "late_s": np.asarray(late)}


# -- command line ------------------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--backend", choices=("sim", "lite6"), required=True)
    ap.add_argument("--config", help="a ControlConfig JSON (default: the built-in defaults)")
    ap.add_argument("--seconds", type=float, default=0.0, help="run time, s (0: until Ctrl+C)")
    ap.add_argument("--port", type=int, help="UDP port to listen on (default: sim.ball_link.PORT)")
    ap.add_argument("--ip", help="lite6: the arm's IP address")
    ap.add_argument("--log", help="cycle log .npz (default: sim/results/<stamp>-live-<backend>/cycles.npz)")
    a = ap.parse_args()
    raise NotImplementedError("filled in with the backends (step 3)")


if __name__ == "__main__":
    main()
