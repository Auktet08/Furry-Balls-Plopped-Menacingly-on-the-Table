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
              ─> PoseShaper (Cartesian acceleration limits: the corners rounded off, joints kept in step)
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
    z    = mirror.step(t)          z_nom - alpha * b(t + tau_lag); past a predicted contact the predicted rebound,
                                   joined along a cubic; blended over 50 ms when a new flight's fit takes over
    xy, tilt = lateral.step(t)     slew-limited toward the committed targets, frozen 70 ms before impact
pose = shaper.step(pose)           acceleration-limited per axis, never overshooting (sim/shaper.py)
send_pose_guarded(pose); log the cycle (sim/cycle_log.py)
wait for t0 + (k+1) dt (a fixed schedule: lateness never accumulates)
```

### Who writes what (one writer per piece of state)

| State | Writer | Reset |
|---|---|---|
| arc points, the fitted arc, bounce_idx | `BallPredictor` (sim/predictor.py) | rebound (points), stale track (all) |
| alpha, z command, refit blend, contact hold | `MirrorLaw` (sim/mirror.py) | stale track |
| xy and tilt targets and commands, drift integral | `LateralTiltController` (sim/controller.py) | stale track |
| the shaped pose and its rates | `PoseShaper` (sim/shaper.py) | never (starts from where the paddle is) |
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
| `shaper.py` | `PoseShaper`: the Cartesian target shaper between the controllers and the guard |
| `guard.py` | `PoseGuard`: box and tilt clamps, IK, singularity and joint-limit checks, joint speed/acceleration clamps (overshoot-free) |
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
| `lite6_check.py` | Read-only checks of the real arm: identity, errors, TCP and FK against the model, RPY convention, start-move path |
| `motion_test.py` | Scripted paddle motion without a ball (eased sines up to the shaper's limit), logged for `fit_lag` |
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

# live, real arm (lab; the full order is docs/lab-bringup-lite6.md)
.venv/bin/python -m sim.lite6_check --ip <arm ip>                   # read-only: must say PASS
.venv/bin/python -m sim.motion_test --backend lite6 --ip <arm ip> --scale 0.25
.venv/bin/python -m sim.fit_lag sim/results/<stamp>-motion-lite6/cycles.npz   # then --set arm.lag=... in the sim
.venv/bin/python -m sim.live --backend lite6 --ip <arm ip>
.venv-calib/bin/python -m sim.live_send live --transform calib/tracker_to_base.json
```

Every live run writes `config.json`, `summary.json` (ticks, episodes, points received/lost, tick lateness) and
`cycles.npz` under `sim/results/<stamp>-live-<backend>/`.

## 4. Results

The standard 200 drops (seed 0): release within 3 cm of the face centre, 15–45 cm high, mount tilt ±1°, and the
arm's dead-time share, restitution, drag, camera latency and noise and calibration error all drawn per drop. A run
passes if the ball is still bouncing in band after 10 s. All rows: 250 Hz control loop, the simulated arm's
response = dead time + servo filter (40 ms lag) with the Lite 6's joint clamps (180°/s, 20 rad/s²).

### Where each version stands

| Code | Pass | Main failures | Folder |
|---|---|---|---|
| Before the refactor (`feat/lite6-arm`: mirror + Cartesian shaper), 500 Hz | 155/200 (77.5%) | walk-off 42 | not committed (baseline worktree) |
| Before the refactor, 250 Hz | 156/200 (78%) | walk-off 40 | not committed (baseline worktree) |
| Branch 1 (`refactor/arch-pseudocode`): the design notes as written | 0/200 | walk-off 189, apex runaway 7, dead ball 4 | `20261216-034857-arch1-pseudocode-n200` |
| **Branch 2 (`refactor/arch-combined`) defaults**, guard at the datasheet 20 rad/s² | **106/200 (53%)** | walk-off 65, off-band 14, dead ball 14 | `20261216-042750-arch2-combined-n200` |
| Branch 2 with `control.guard.qdd_max=25` | 125/200 (62.5%) | walk-off 54, dead ball 16 | `20261216-042554-ladder6-guard-limit` |

### The ladder (branch 2, cumulative, same drops)

Each piece that earlier testing had proved, or that a trace pointed to, is a config switch. The design notes' choice
stays selectable, so every row is a `sweep compare` variant on the same code.

| Step | Pass | Main failures | Why |
|---|---|---|---|
| design notes as written | 0 | walk-off 189 | |
| + target shaper (`control.shaper.enabled`) | 0 | walk-off 131, dead ball 68 | the paddle now follows its command in step, but the command itself is wrong after a contact (next rows) |
| + blend only on a new flight (`mirror.blend_on`) | 0 | walk-off 136, dead ball 64 | a blend restarted on every refit (every frame) acts as a 50 ms lag filter |
| + predicted-rebound bridge (`mirror.bridge`) | 29 | walk-off 158 | the old arc extrapolated below the contact plane kept the paddle rising ~4.5 cm for ~140 ms after each contact, so it was still coming down at the next one |
| + cubic turn (`mirror.turn`) | 33 | walk-off 158 | impact speed ratio 0.83 → 0.98 |
| + alpha from each flight's fit (`mirror.alpha_from`) | 33 | walk-off 156 | no step in the command when alpha is committed at the apex (b largest there) |
| + drift gain 0.3 (`lateral.drift_gain`) | 43 | walk-off 148 | the old controller's gain |
| + level face on the first bounce only (`lateral.level_through_bounce=0`) | 71 | walk-off 114 | a level second bounce lets the first bounce's sideways speed walk the ball off |
| + overshoot-free joint limiter (`guard.joint_limiter=braking`) | **106** | walk-off 65 | see below |
| (guard limit 25 or 30 rad/s² instead of 20) | 125 | walk-off 54 | same as no joint clamp at all (125) |

Tried and dropped (same drops, on top of the row before): no lateral freeze before impact (69 vs 71); 6 frames
before a rebound flight is fitted (92 vs 106); clamping the total tilt instead of each axis (no change: the 6° clamp
never binds); shaper vertical limit 4 m/s² instead of 5 (92 vs 106: more dead balls, the turn at a contact needs the
acceleration); scaling every joint's speed change together instead of each joint braking on its own (94 vs 106).

### The guard's joint clamp

The design notes put a joint speed and acceleration clamp in the backend, a plain rate limiter on the streamed
targets. Two things make it the biggest single cost after the vertical fixes:
- at the working pose joint 2 needs ~4.8 rad/s² per m/s² of vertical paddle acceleration, so the shaper's 5 m/s²
  (which the turn at a contact needs) asks ~24 rad/s², above the datasheet's 20, on a quarter of the ticks;
- a rate limiter that is behind its target only starts to decelerate once it is past it, so each of those stretches
  ends in an overshoot. On drop 0 the guard's own joint 2 target swung 12° past the IK solution, and the face ended
  6–8 cm above its command and tilted 10–14°.

The "braking" limiter closes on each joint's target no faster than it can still stop on it (the shaper's own rule,
per joint): 69 → 106. It still falls behind while the demand stays above the limit. At 25 rad/s² it never binds,
and the guard then costs nothing (125, the same as no clamp).

**Before raising the limit on the real arm**, run `sim.motion_test` with `--set control.guard.qdd_max=25`. Its
2.5 Hz segment moves the paddle at the shaper's 5 m/s², asking ~24 rad/s² of joint 2. Watch for controller C-codes,
and check in the cycle log that q_actual follows q_cmd. If the arm takes it, bounce with `control.guard.qdd_max=25`.

### Still behind the old code (62.5% against 78% with the limit raised)

Not found tonight. Pieces of the old controller not brought back:
- its lateral moves were cosine moves timed from the commitment;
- its drift integral used the measured impact positions (the camera's impact events), where the new one uses the
  predicted ones;
- its first fall started from the mirror's pose for the target apex, not the park height.

The remaining failures are mostly walk-off: lateral, not vertical (impact speed ratio 0.98).
