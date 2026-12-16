# sim/ — the bouncer's control code, and the MuJoCo simulation it is tested in

One UFACTORY Lite 6 bounces a ping-pong ball on a paddle, watched by a stereo camera bar. The same control loop drives
the simulated arm at home and the real arm in the lab. Only three plug-ins change: the ball source, the arm backend
and the clock.

The record before this layout (rhythm strategy, UR10e/UR5e, the staged controller, every study up to 2026-12-15) is
in [docs/history/sim-README-2026-12-15.md](../docs/history/sim-README-2026-12-15.md). Its result folders are still in
`sim/results/`.

## 1. Architecture: two processes

```
  cameras ──> PROCESS 1: vision sender (sim/live_send.py, ~120 Hz)          .venv-calib (cv2, aniposelib)
              spike/track3d.py's stereo tracker -> tracker-to-base transform (sim/calibration.py)
              -> bounce-volume check -> one UDP packet per point (sim/ball_link.py: seq, t_cap, x, y, z)
                         │  127.0.0.1:5006, non-blocking, a few µs
                         v
              PROCESS 2: control loop (sim/live.py, 250 Hz)                  .venv
              BallPredictor ─> MirrorLaw (height) + LateralTiltController (xy, tilt) ─> PaddlePose
              ─> backend.send_pose_guarded(pose, dt): PoseGuard (box, tilt, IK, singularity, joint speed/accel)
                 ├─ MuJoCoSimBackend (sim/sim_backend.py): the command-path model of the arm's response
                 └─ Lite6Backend (sim/lite6_backend.py): xArm SDK, Mode 1, set_servo_angle_j
```

Both processes run inside WSL2 on the lab machine and stamp with `time.perf_counter` (CLOCK_MONOTONIC), so a
point's capture time compares with the control clock directly.

### One control tick (`ControlLoop.tick`, sim/live.py)

```
drain every queued ball point -> predictor.ingest_point -> on a refit or a new bounce: mirror.on_refit
if no point for stale_track_s (250 ms): end the episode (reset predictor, mirror, lateral; gc.enable + collect)
                                         and ease the paddle back to its park pose
else:
    flight = predictor.predict_flight()
    once per bounce, at that flight's apex: mirror.update_energy_gain(apex height)   (alpha)
                                            lateral.commit_at_apex(...)               (xy target, tilt target)
    z    = mirror.step(t)          z_nom - alpha * b(t + tau_lag), blended over 50 ms after a refit, contact hold
    xy, tilt = lateral.step(t)     slew-limited toward the committed targets, frozen 70 ms before impact
send_pose_guarded(pose); log the cycle (sim/cycle_log.py)
wait for t0 + (k+1) dt (a fixed schedule: lateness never accumulates)
```

### Who writes what (one writer per piece of state)

| State | Writer | Reset |
|---|---|---|
| arc points, the fitted arc, bounce_idx | `BallPredictor` (sim/predictor.py) | rebound (points), stale track (all) |
| alpha, z command, refit blend, contact hold | `MirrorLaw` (sim/mirror.py) | stale track |
| xy and tilt targets and commands, drift integral | `LateralTiltController` (sim/controller.py) | stale track |
| q_cmd, qd_cmd | `PoseGuard` inside the backend (sim/guard.py) | start-up only |
| episode flag, last point time, last committed bounce | `ControlLoop` (sim/live.py) | episode start/end |

### In simulation

`sim/world.py` runs the *same* `ControlLoop`. Its ball source is the simulated camera (`SimCamera`, sim/camera.py:
missing frames, stamp jitter and alias, the paddle-hidden window around contacts, noise, calibration error, latency),
its backend is `MuJoCoSimBackend`, and its clock's `wait_until` steps the physics (0.5 ms steps: ballistic flight
with drag, the analytic impact law of sim/impact.py, grip slip).

## 2. Files

| File | What it is |
|---|---|
| `config.py` | Every setting, as dataclasses: `ControlConfig` (loop, predictor, mirror, lateral, guard), `Lite6Config`, and for the sim `RunConfig` (control + physics + arm response + camera + drop). JSON save/load refuses unknown keys. |
| `geometry.py` | `PaddlePose` (x, y, z, roll, pitch, yaw; normal = Ry(pitch) Rx(roll) z), rotations, `move_toward`, `smoothstep` |
| `ballistics.py` | `Arc` (fixed-g flight) and `fit_arc`; drag; the steady bounce that gives alpha_0 |
| `predictor.py` | `BallPredictor`: release detection, arc fits, rebound and break detection, `eval_lookahead`, `predict_flight` |
| `mirror.py` | `MirrorLaw`: the vertical mirror law with energy gain, refit blend, contact hold, first-fall ease |
| `controller.py` | `LateralTiltController`: follow box, level first bounces, reflection tilt, drift integral, slews, freeze |
| `guard.py` | `PoseGuard`: box and tilt clamps, IK, singularity and joint-limit checks, joint speed/acceleration clamps |
| `backend.py` | The `ArmBackend` interface (`send_pose_guarded`, `shutdown`) and `ArmFeedback` |
| `sim_backend.py` | `MuJoCoSimBackend`: guard -> command-path model (sim/command_path.py) |
| `lite6_backend.py` | `Lite6Backend`: the real arm through the xArm SDK |
| `live.py` | `ControlLoop` and the live command line (`--backend sim` ghost / `--backend lite6`) |
| `realtime.py` | `RealClock` (sleep, then spin the last 0.5 ms), `raise_process_priority` |
| `cycle_log.py` | `CycleLogger`: per-tick columns preallocated, one .npz at the end |
| `ball_link.py` | UDP packet format, `BallSender`, `UdpBallSource` (loss counting) |
| `live_send.py` | Process 1: track3d live or a recorded take -> transform -> bounce volume -> UDP |
| `calibration.py`, `fit_transform.py` | The tracker-to-base transform; Kabsch fit from matched points (lab procedure in its docstring) |
| `fit_lag.py` | Fit the arm's dead time and servo filter from a live run's cycle log |
| `lite6_check.py` | Lab bring-up checks for the real arm (connection, kinematics, slow motions) |
| `scene.py` | The MuJoCo model (Menagerie Lite 6 + clamp + paddle), `Arm` (FK, IK, Jacobian, envelope), working pose |
| `command_path.py` | The arm's response model: dead time + critically damped filter + joint clamps; `fit_from_log` |
| `camera.py` | `SimCamera` |
| `impact.py` | Ball-paddle impact law (normal and tangential restitution, moving tilted face) |
| `world.py` | `SimWorld`, `SimClock`, `run_episode`, the episode summary |
| `run.py` | One simulated episode (summary, cycle log, optional video or viewer) |
| `sweep.py` | The standard drop set and the studies built on it (`compare` for side-by-side variants) |
| `r8_real.py` | The predictor's fixed-g fit on recorded real flights vs the sim camera (needs `runs/`) |

## 3. How to run

```
.venv/bin/python -m pytest sim/tests                                # unit tests (no hardware, no runs/)

# simulation
.venv/bin/python -m sim.run --label try --video                     # one episode -> sim/results/<stamp>-try/
.venv/bin/python -m sim.run --set control.mirror.tau_lag=0.05 --view
.venv/bin/python -m sim.sweep dropset                               # the standard 200 drops (~1 min on 14 cores)
.venv/bin/python -m sim.sweep compare --variant base "" --variant lag50 "control.mirror.tau_lag=0.05"

# live, ghost arm (real or replayed ball, simulated arm)
.venv/bin/python -m sim.live --backend sim --view
.venv/bin/python -m sim.live_send replay runs/<track3d take> --repeat 3        # or: .venv-calib/... live ...

# live, real arm (lab)
.venv/bin/python -m sim.lite6_check --ip <arm ip>                   # bring-up checks first
.venv/bin/python -m sim.live --backend lite6 --ip <arm ip>
.venv-calib/bin/python -m sim.live_send live --transform calib/tracker_to_base.json
.venv/bin/python -m sim.fit_lag sim/results/<stamp>-live-lite6/cycles.npz     # then --set arm.lag=... in the sim
```

Every live run writes `config.json`, `summary.json` (ticks, episodes, points received/lost, tick lateness) and
`cycles.npz` under `sim/results/<stamp>-live-<backend>/`.

## 4. Results

The standard 200 drops (seed 0): release within 3 cm of the face centre, 15–45 cm high, mount tilt ±1°, and the
arm's dead-time share, restitution, drag, camera latency and noise and calibration error all drawn per drop. A run
passes if the ball is still bouncing in band after 10 s.

| Code | Loop | Pass | Main failures | Folder |
|---|---|---|---|---|
| Before the refactor (`feat/lite6-arm`: mirror + Cartesian target shaper) | 500 Hz | 155/200 (77.5%) | walk-off 42 | baseline worktree, not committed |
| Before the refactor | 250 Hz | 156/200 (78%) | walk-off 40 | baseline worktree, not committed |
| Branch 1: the design pseudocode as written | 250 Hz | 0/200 | walk-off 189, apex runaway 7, dead ball 4 | `20261216-034857-arch1-pseudocode-n200` |

Why branch 1 fails (traced on single runs): the arm cannot follow the command.

1. **Joint-by-joint clamps distort the path.** The guard's per-joint acceleration clamp (20 rad/s²) acts on almost
   every tick of the stroke and on different joints by different amounts, so the face lags the command by 5–9 cm
   and leaves the vertical line. That is the result `feat/lite6-arm` already found ("without the shaper: 0/200"):
   the Lite 6 needs its motion shaped in Cartesian space before the IK.
2. **Overshoot after contact.** Until the first post-contact fit, the old arc is extrapolated below the contact
   plane, so the command keeps rising about 4.5 cm past contact.
3. **The refit blend restarts every frame.** A 50 ms blend restarted on every refit (every camera frame) acts as a
   50 ms lag filter on the mirror.

Branch 2 (`refactor/arch-combined`) puts back the pieces earlier testing proved, one at a time, each compared on the
same 200 drops.
