# Control and simulation: the bouncer's control code, and the MuJoCo simulation it is tested in

One UFACTORY Lite 6 bounces a ping-pong ball on a paddle, watched by a stereo camera bar. The same control loop drives
the simulated arm at home and the real arm in the lab. Only three plug-ins change: the ball source, the arm backend
and the clock.

The code is the `bouncer` package (layout and rules: [architecture.md](architecture.md)); this document is how it
works and what the simulation found. The record before this layout (rhythm strategy, UR10e/UR5e, the staged
controller, every study up to 2026-12-15) is in [history/sim-README-2026-12-15.md](history/sim-README-2026-12-15.md);
it names files by their old paths (`sim/<name>.py`; [architecture.md](architecture.md) section 11 maps them). Result
folders, old and new, are in `results/`.

## 1. Architecture: two processes

```
  cameras ──> PROCESS 1: vision sender (bouncer/bounce/sender.py, ~120 Hz)         .venv-calib (cv2, aniposelib)
              stereo tracker (bouncer/vision/stereo.py) -> tracker-to-base transform (bouncer/vision/transform.py)
              -> bounce-volume check -> one UDP packet per point
                 (bouncer/bounce/ball_link.py: seq, t_cap, t_send, x, y, z)
                         │  127.0.0.1:5006, non-blocking, a few µs
                         v
              PROCESS 2: control loop (bouncer/bounce/control/loop.py, 250 Hz)   .venv
              BallPredictor ─> MirrorLaw (height) + LateralTiltController (xy, tilt) ─> PaddlePose
              ─> PoseShaper (Cartesian acceleration limits: the corners rounded off, joints kept in step)
              ─> backend.send_pose_guarded(pose, dt): PoseGuard (box, tilt, IK, singularity, joint speed/accel)
                 ├─ MuJoCoSimBackend (bouncer/bounce/sim/backend.py): the command-path model of the arm's response
                 └─ Lite6Backend (bouncer/robot/lite6.py): xArm SDK, Mode 1, set_servo_angle_j
```

The cameras run on native Windows (2026-12-16), so the vision process does too. The control process can run on
Windows as well (one `perf_counter` clock, `127.0.0.1`; the simplest) or inside WSL2 (mirrored networking, or
`bouncer send ... --host <WSL address>` with `bouncer live --bind 0.0.0.0` in NAT mode). Either way each packet
carries its capture and send times on the vision process's clock, and the control process maps them onto its own
clock (link version 2, bouncer/bounce/ball_link.py), drops points older than 0.5 s, and discards what queued during the
arm's start move.

### One control tick (`ControlLoop.tick`, bouncer/bounce/control/loop.py)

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
pose = shaper.step(pose)           acceleration-limited per axis, never overshooting (bouncer/bounce/control/shaper.py)
send_pose_guarded(pose); log the cycle (bouncer/bounce/control/cycle_log.py)
wait for t0 + (k+1) dt (a fixed schedule: lateness never accumulates)
```

### Who writes what (one writer per piece of state)

| State | Writer | Reset |
|---|---|---|
| arc points, the fitted arc, bounce_idx | `BallPredictor` (control/predictor.py) | rebound (points), stale track (all) |
| alpha, z command, refit blend, contact hold | `MirrorLaw` (control/mirror.py) | stale track |
| xy and tilt targets and commands, drift integral | `LateralTiltController` (control/lateral.py) | stale track |
| the shaped pose and its rates | `PoseShaper` (control/shaper.py) | never (starts from where the paddle is) |
| q_cmd, qd_cmd | `PoseGuard` inside the backend (robot/guard.py) | start-up only |
| episode flag, last point time, last committed bounce | `ControlLoop` (control/loop.py) | episode start/end |

### In simulation

`bouncer/bounce/sim/world.py` runs the *same* `ControlLoop`. Its ball source is the simulated camera (`SimCamera`,
bouncer/bounce/sim/camera.py: missing frames, stamp jitter and alias, the paddle-hidden window around contacts, noise,
calibration error, latency), its backend is `MuJoCoSimBackend`, and its clock's `wait_until` steps the physics
(0.5 ms steps: ballistic flight with drag, the analytic impact law of bouncer/bounce/sim/impact.py, grip slip).

The simulated stamps carry ±1 ms of white jitter. The real cameras' stamps on Windows are worse and correlated:
frames are handed over on a 16 ms tick, so each stamp is 0–12 ms late in a 4.4 Hz sawtooth (standard deviation
~3 ms; CAMERAS.md §4, 2026-12-17). The sim does not model that yet; white jitter of the same size costs one drop
of 200 (`results/20261217-075042-camstamp-jitter4ms`).

## 2. Files

All under `bouncer/`. Tests are in `tests/`, one file per module or command (`tests/fakes.py` holds the control
loop's fake plug-ins).

| File | What it is |
|---|---|
| `config.py` | Settings every task shares: `GuardConfig`, `Lite6Config`, and the machinery (JSON save/load refuses unknown keys; `--set` overrides) |
| `bounce/config.py` | Bounce's settings, as dataclasses: `ControlConfig` (loop, predictor, mirror, lateral, guard), and for the sim `RunConfig` (control + physics + arm response + camera + drop). `--config`/`--set`/`--seed` for every command that takes a RunConfig. |
| `geometry.py` | `PaddlePose` (x, y, z, roll, pitch, yaw; normal = Ry(pitch) Rx(roll) z), rotations, `move_toward`, `smoothstep` |
| `scene.py` | The MuJoCo model (Menagerie Lite 6 + clamp + paddle), `Arm` (FK, IK, Jacobian, envelope), working pose |
| `bounce/ball_link.py` | The UDP link: packet format v2, `BallSender`, `UdpBallSource` (clock mapping, loss and staleness counting) |
| `paths.py`, `results.py` | Where things live (results/, runs/, calib/, config/, the Menagerie); result folders and their JSON |
| `bounce/control/ballistics.py` | The ball model: `Arc` and `fit_arc` (gravity alone), `DragArc` and `fit_drag_arc` (gravity and quadratic drag in closed form, the default: `ControlConfig.ball_drag`); the steady bounce that gives alpha_0 |
| `bounce/control/predictor.py` | `BallPredictor`: release detection, arc fits, rebound and break detection, `eval_lookahead`, `predict_flight` |
| `bounce/control/mirror.py` | `MirrorLaw`: the vertical mirror law with energy gain, refit blend, predicted-rebound bridge, cubic turn at a contact, first-fall ease from where the paddle waits |
| `bounce/control/lateral.py` | `LateralTiltController`: follow box, level first bounces, reflection tilt, drift integral, slews, freeze |
| `bounce/control/shaper.py` | `PoseShaper`: the Cartesian target shaper between the controllers and the guard |
| `bounce/control/loop.py` | `ControlLoop`: one tick, episodes, the fixed schedule, shutdown |
| `bounce/control/live.py` | `bouncer live`: the control process (`--backend sim` ghost / `--backend lite6`) |
| `bounce/control/realtime.py` | `RealClock` (sleep, then spin the last 0.5 ms), `raise_process_priority` |
| `bounce/control/cycle_log.py` | `CycleLogger`: per-tick columns preallocated, one .npz at the end |
| `robot/backend.py` | The `ArmBackend` interface (`send_tcp_pose`; `send_pose_guarded`, the bounce adapter onto it; `shutdown`) and `ArmFeedback` |
| `robot/tool.py` | `Tool`: TCP offset and payload of what is on the flange |
| `bounce/paddle.py` | The paddle as the arm's tool: the guard's limits (box around the nominal face, tilt from +z) and its `Tool` |
| `robot/guard.py` | `PoseGuard`: the task's box and tool-axis clamps (`GuardLimits`), IK, singularity and joint-limit checks, joint speed/acceleration clamps (braking: no overshoot on a steady target, and it allows for the target's own acceleration) |
| `robot/lite6.py` | `Lite6Backend`: the real arm through the xArm SDK |
| `robot/fake_xarm.py` | `FakeXArmAPI`: the SDK's calls the backend and `lite6-check` use, for tests and `lite6-check --fake` |
| `vision/camera.py`, `detector.py` | The Arducams (discovery, capture threads, stamps) and the brightness ball detector |
| `vision/stereo.py`, `events.py` | The stereo tracker (pairing, triangulation, aliases, camB delay lock) and per-bounce events |
| `vision/pipeline.py` | `TrackingPipeline`: the tracking thread (detections in, points out to the listeners at once, then to the caller's event finder), the off-thread delay search |
| `vision/live.py`, `preview.py`, `takes.py` | `bouncer track`: cameras + pipeline + window (or headless); takes and their offline replay |
| `bounce/sender.py` | `bouncer send`: the live tracker or a recorded take -> transform -> bounce volume -> UDP |
| `vision/transform.py` | `RigidTransform`: the tracker-to-base transform and its JSON file |
| `vision/track_file.py` | `take_points`: a take's accepted points from track.csv, without OpenCV |
| `bounce/sim/backend.py` | `MuJoCoSimBackend`: guard -> command-path model (bounce/sim/command_path.py) |
| `bounce/sim/command_path.py` | The arm's response model: dead time + critically damped filter + joint clamps; `fit_from_log` |
| `bounce/sim/camera.py` | `SimCamera` |
| `bounce/sim/impact.py` | Ball-paddle impact law (normal and tangential restitution, moving tilted face) |
| `bounce/sim/world.py` | `SimWorld`, `SimClock`, `run_episode`, the episode summary |
| `bounce/sim/run.py` | `bouncer sim`: one simulated episode (summary, cycle log, optional video or viewer) |
| `bounce/sim/sweep.py` | `bouncer sweep`: the standard drop set and the studies built on it (`compare` for side-by-side variants, `levels`) |
| `bounce/sim/levels.py` | The simulation's levels, L0 (perfect ball data, ideal arm) to L4 (the lab's measured camera latency): `sweep levels`, `sim --level` |
| `tools/fit_transform.py` | Kabsch fit of the tracker-to-base transform from matched points (lab procedure in its docstring) |
| `bounce/tools/fit_lag.py` | Fit the arm's dead time and servo filter from a live run's cycle log |
| `tools/lite6_check.py` | Read-only checks of the real arm: identity, errors, TCP and FK against the model, RPY convention, start-move path |
| `bounce/tools/motion_test.py` | Scripted paddle motion without a ball, logged: eased sines inside the datasheet limits for first motions and `fit-lag`, and `--probe` strokes (~22 and ~27 rad/s² on joint 2) that measure how much joint acceleration the arm follows |
| `bounce/tools/r8_real.py` | The predictor's fit (fixed g, or with drag: `--pred-drag`) on recorded real flights vs the sim camera (needs `runs/`) |
| `tools/cam_check.py`, `detect_tune.py`, `latency_check.py` | Camera tools: both views and frame rates, detector tuning, glass-to-stamp latency |

## 3. How to run

Every command is `python -m bouncer <command>` (or `bouncer <command>` after `pip install -e .`); `--help` on any
of them lists its options.

```
.venv/bin/python -m pytest                                          # unit tests (no hardware, no runs/)

# simulation
.venv/bin/python -m bouncer sim --label try --video                 # one episode -> results/<stamp>-try/
.venv/bin/python -m bouncer sim --set control.mirror.tau_lag=0.05 --view
.venv/bin/python -m bouncer sweep dropset                           # the standard 200 drops (~1 min on 14 cores)
.venv/bin/python -m bouncer sweep compare --variant base "" --variant lag50 "control.mirror.tau_lag=0.05"
.venv/bin/python -m bouncer sweep levels                            # L0-L4: perfect ball data up to the lab's latency
.venv/bin/python -m bouncer sim --level L1 --view                   # one episode, perfect ball data, the Lite 6

# live, ghost arm (real or replayed ball, simulated arm)
.venv/bin/python -m bouncer live --backend sim --view
.venv/bin/python -m bouncer send replay runs/<track3d take> --repeat 3        # or: .venv-calib/... send live ...

# live, real arm (lab; the full order is docs/lab-bringup-lite6.md)
.venv/bin/python -m bouncer lite6-check --ip <arm ip>               # read-only: must say PASS
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <arm ip> --scale 0.25
.venv/bin/python -m bouncer fit-lag results/<stamp>-motion-lite6/cycles.npz   # then --set arm.lag=... in the sim
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <arm ip> --probe --set control.guard.qdd_max=25
.venv/bin/python -m bouncer live --backend lite6 --ip <arm ip>
.venv-calib/bin/python -m bouncer send live --transform calib/tracker_to_base.json
```

On Windows `.venv/bin/python` is `.venv\Scripts\python`. Every live run writes `config.json`, `summary.json`
(ticks, episodes, points received/lost/too old, tick lateness, the clock offset) and `cycles.npz` under
`results/<stamp>-live-<backend>/`.

## 4. Results

The standard 200 drops (seed 0): release within 3 cm of the face centre, 15–45 cm high, mount tilt ±1°, and the
arm's dead-time share, restitution, drag, camera latency and noise and calibration error all drawn per drop. A run
passes if the ball is still bouncing in band after 10 s. All rows: 250 Hz control loop, the simulated arm's
response = dead time (±2 ms jitter) + servo filter (40 ms lag) with the Lite 6's joint clamps (180°/s, 20 rad/s²),
unless a row says otherwise. Differences of a few drops are within the set's noise.

### Where each version stands

| Code | Pass | Main failures | Folder |
|---|---|---|---|
| Before the refactor (`feat/lite6-arm`: mirror + Cartesian shaper), 500 Hz | 155/200 (77.5%) | walk-off 42 | `20261216-033217-old-500hz-n200` |
| Before the refactor, 250 Hz | 156/200 (78%) | walk-off 40 | `20261216-033320-old-250hz-n200` |
| Branch 1 (`refactor/arch-pseudocode`): the design notes as written | 0/200 | walk-off 189, apex runaway 7, dead ball 4 | `20261216-034857-arch1-pseudocode-n200` |
| **Branch 2 (`refactor/arch-combined`) defaults**: guard at the datasheet 20 rad/s², the simulated arm clamping at 20 too | **141/200 (70.5%)** | walk-off 50, off-band 7 | `20261216-053539-final-limits` |
| Branch 2, guard and arm at 25 | 190/200 (95%) | walk-off 6 | `20261216-052316-first-fall-apex-pose` |
| Before the refactor, its arm at 25 / 30 | 192 / 196 (96 / 98%) | off-band 5, walk-off 3 / walk-off 2 | `20261216-050825-old-250hz-a25`, `-051108-old-250hz-a30` |
| Branch 2, guard and arm at 30 | 196/200 (98%) | walk-off 2, off-band 2 | `20261216-053539-final-limits` |
| Main with the JOOLA mount (handle along the wrist, 2026-12-18) | 137/200 (68.5%) | walk-off 45, off-band 12, runaway 4 | `20261218-020410-paddle-mount-carbon-control` |
| **+ the ball model with drag (`control.ball_drag` 0.131): the defaults** | **147/200 (73.5%)** | walk-off 44, off-band 6, runaway 3 | `20261218-032655-ball-drag-regression` |

The old code had no joint clamp in its guard: only the simulated arm's own clamp limited it. Branch 2 with no
guard clamp either: 146 with the arm at 20, 188 at 25 (`like-for-like-old`). With an arm that can do 25 rad/s² or
more the two codes are level (188 or 190 against 192, a few drops apart). At the datasheet's 20, branch 2 trails
by 15: the guard's clamp costs 5 of them (141 against 146), and the other 10 (146 against 156, mostly walk-offs in
both) are not traced yet. Most walk-offs at 20 come from the simulated arm's jitter ("Joint acceleration" below),
so the lab probe decides how much of this gap is real.

### Simulation levels: from perfect ball data to the lab

`bouncer sweep levels` runs the standard drops at five levels (`bouncer/bounce/sim/levels.py`). Each level's
overrides go onto every drop after its draw, so every level runs the same 200 drops; the mount tilt, restitution,
drag and the arm's dead-time share stay drawn per drop. JOOLA mount, guard and simulated arm at 20 rad/s²:

| Level | Ball data | Arm | Fixed-g ball model | With drag (the default) |
|---|---|---|---|---|
| L0 | perfect: the true centre every frame at 120 Hz, at once, never hidden, no calibration error | ideal: follows the guard's targets at once; the mirror's lag 0 | 200 | 200 |
| L1 | perfect | the simulated Lite 6 (40 ms lag, ±2 ms jitter, 20 rad/s² clamp) | 192 (walk-off 8) | 190 (walk-off 10) |
| L2 | + camera timing: 10-40 ms latency, ±1 ms stamp jitter, 4% missing, alias stretches, 168 ms hidden around each contact | Lite 6 | 145 (walk-off 44, off-band 6) | 159 (walk-off 32, off-band 4) |
| L3 | + 1.1 mm noise and the 5 mm / 0.5° calibration error: **the standard drops** | Lite 6 | 137 (walk-off 45, off-band 12) | 147 (walk-off 44, off-band 6) |
| L4 | + the measured camera latency, 55 ms (CAMERAS.md section 4: ~40 ms glass to stamp, 12-16 ms pairing) | Lite 6 | 89 (walk-off 67, off-band 33) | 111 (walk-off 66, off-band 15) |

Folders: `20261218-030608-levels` (fixed g, the defaults before the drag model) and `20261218-031550-levels-ball-drag`.

**With perfect ball data the control law holds every drop on an ideal arm, and the simulated Lite 6 loses 8-10.**
Everything below L1 is what the cameras cost. Which part of the timing (fixed-g model; `20261218-023320-explore-timing-parts`,
each part alone on top of L1, then noise and calibration error apart on top of L2):

| Added | Pass | | Added to L2 | Pass |
|---|---|---|---|---|
| latency 10-40 ms | 181 | | noise 1.1 mm | 134 |
| the ball hidden 84 ms either side of a contact | 169 | | calibration error 5 mm / 0.5° | 147 |
| stamp aliases | 192 | | | |
| stamp jitter ±1 ms | 193 | | | |
| 4% missing frames | 194 | | | |

The losses come from the ball being hidden near the paddle and seen late, together (L2: 145, more than the parts
alone), and noise costs a little once each flight is seen briefly. Aliases, jitter, missing frames and the
calibration error cost nothing measurable.

### The ball filter: what it needs

The predictor's fit is the ball filter: with the ballistic model fixed, a least-squares fit of the whole flight is
the estimate a Kalman filter without process noise converges to. It would differ only by modelling what the fit
leaves out. Three candidates, decided on the levels:

- **Drag: needed, and now the default.** Turning the ball's drag off in the world (an upper bound on what a perfect
  model could win) gains only 3 at L1, but 20-50 once the ball is hidden near contacts and late (L1 + hidden
  169 -> 189, L2 145 -> 169, L3 137 -> 165, L4 89 -> 139; `20261218-023844-explore-drag-under-timing`). Part of that
  is physical: a ball without drag needs ~20% less paddle speed, which matters while the joint-acceleration clamp
  binds. With guard and arm at 30 rad/s² the standard drops don't care (196 with and without drag), but at 55 ms
  latency drag still costs 28 (163 -> 191; apex off-band 24 -> 1), so the fixed-g model's error is real there
  (`20261218-025057-explore-drag-vs-accel`). An effective g instead (9.7, 9.5) loses 5-9 on the standard drops
  and wins 5 at L4 (`20261218-024346-explore-effective-g`). So the ball model now includes drag (`ControlConfig.ball_drag`, kd 0.131
  /m: the sim's ball, Cd 0.47): the predictor fits `DragArc`s (closed form about the apex, `ballistics.py`), and
  the mirror's flights, its predicted rebound across the hidden window and the tilt's launch speed use the same
  model. Result in the table above: +14 at L2, +10 on the standard drops, +22 at L4; at 30 rad/s² 196 -> 196 and,
  at L4, 163 -> 179 with apex off-band 24 -> 10 (`20261218-032340-ball-drag-accel30`). On a 25 cm bounce seen as
  the camera sees it, the fixed-g fit puts the contact ~1 ms early and 45 mm/s too fast; the drag fit within 0.1 ms
  (`tests/test_ballistics.py`). On the real ball it is unchecked: the sources disagree on how much drag it has
  (`docs/measurements-to-verify.md`, "Ball drag"). On the first 800x600 takes run `bouncer r8-real --pred-drag
  0.131` against `--pred-drag 0`; `--set control.ball_drag=0` gives back the gravity-only model, drop for drop.
- **Smoothing (noise): not needed.** Noise costs ~10 drops at L2 (145 -> 134), and the fit already uses every point
  of the flight; a Kalman filter on the same model would give the same estimate.
- **An outlier gate: not decided.** One point 5 cm off the arc ends the flight (`break_distance`), so a single bad
  point can lose a rally. The tracker's reprojection check and the sender's bounce volume remove most bad points
  first, and the simulated camera makes none. Count the points off their flight's arc on the first 800x600 takes.

What remains after the drag model is mostly the camera's latency (L3 -> L4: 147 -> 111) and the arm's acceleration
(L1: 190 at 20 rad/s²; "Joint acceleration" below). The pairing wait and frame-clock stamps (CAMERAS.md, section
4; docs/architecture.md, section 3) are the latency levers.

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
| + overshoot-free joint limiter (`guard.joint_limiter=braking`) | 106 | walk-off 65 | see "The guard's joint clamp" |
| + braking that allows for the target's own acceleration (`guard.joint_limiter=braking_acc`, `brake_floor=0.05`) | 121 | walk-off 59, dead ball 12 | the same section |
| + the first fall from the mirror's apex pose (`mirror.first_fall_from=apex_pose`) | **141** | walk-off 50 | see "Dead balls" |

Tried and dropped (same drops, on top of the row before): no lateral freeze before impact (69 vs 71); 6 frames
before a rebound flight is fitted (92 vs 106); clamping the total tilt instead of each axis (no change: the 6° clamp
never binds); shaper vertical limit 4 m/s² instead of 5 (92 vs 106: more dead balls, the turn at a contact needs the
acceleration); scaling every joint's speed change together instead of each joint braking on its own (94 vs 106);
faster sideways moves, shaper `acc_xy` 1 / 2 / 5 m/s² instead of 0.5 (82 / 59 / 2 vs 106: sideways acceleration
adds to the joints' load); shaper vertical limit 4.5 with `braking_acc` (116 vs 121); `brake_floor` 0.01 / 0.1 /
0.2 / 0.5 (125 / 121 / 115 / 108; 0.05 is the middle of the flat part). With the last row in place, "braking"
instead of "braking_acc" passes 122 against 141.

### Dead balls: where the paddle waits for a drop

At 25/25 before the last row, all 15 dead balls were low drops (15–22 cm against the 25 cm target). The paddle
waited at the nominal height, so the first-fall ease had to bring the mirror term in from 0: the whole dip came late
in the fall, and one arm lag before the contact the command was still going down (on a 15 cm drop: −0.02 m/s where
the mirror wants +0.21). The ball met a paddle that wasn't rising, left with less energy than it came with, the
predicted rebound (which assumes the paddle rose) was too high, and every later contact repeated it (drop 50: paddle
speed at contact ~0 where 0.27 m/s was asked; dead after 6 bounces). The code before the refactor waited at the
mirror's own pose for a ball at the target apex, alpha_0 × h_target = 2.5 cm below nominal, and eased alpha from the
value that matches it: most drops then need little or no ease. Brought back as `mirror.first_fall_from=apex_pose`:
dead balls 15 → 0, and walk-offs 17 → 6, since many were the knock-on of a bad first contact (25/25: 164 → 190;
no joint clamps at all: 173 → 195).

### The guard's joint clamp

The design notes put a joint speed and acceleration clamp in the backend, a plain rate limiter on the streamed
targets. At the datasheet's 20 rad/s² it is the biggest single cost after the vertical fixes:
- bouncing asks up to ~24 rad/s² of joint 2 on about a quarter of the ticks (a pure vertical stroke asks ~3.75
  rad/s² per m/s² of paddle acceleration; the rest comes with the sideways and tilt moves);
- a rate limiter that is behind its target only starts to decelerate once it is past it, so each of those stretches
  ends in an overshoot. On drop 0 the guard's own joint 2 target swung 12° past the IK solution, and the face ended
  6–8 cm above its command and tilted 10–14°.

"braking" closes on each joint's target no faster than it can still stop on it (the shaper's own rule, per joint):
69 → 106. It assumes the target keeps its speed while the joint brakes. The shaped command reversing at a contact
breaks that: it accelerates toward the joint harder than the joint can, the joint overshoots, chases back, and the
guard settles into a bang-bang swing (on drop 0: joint 2 between ±3 rad/s, the face ±75 mm around a ±30 mm
command, the acceleration clamp acting on every tick). "braking_acc" counts on only the braking left after the
target's own acceleration toward the joint (never below `brake_floor` × the limit): 106 → 121 (122 → 141 with the
apex-pose first fall). On a 2 cm, 3 Hz stroke (27 rad/s² asked) the worst joint error is 3.7° against 6.6°
("braking") and 17.5° ("rate").

### Joint acceleration: the setting that matters most

Guard and simulated arm at the same limit (branch 2 defaults otherwise; for today's defaults, the JOOLA mount and the
ball model with drag, see the end of this section):

| limit, rad/s² | 20 | 22 | 25 | 30 |
|---|---|---|---|---|
| pass of 200 | 141 | 169 | 190 | 196 |

At 20, much of the loss is the simulated arm, not the controller. Its model (dead time with ±2 ms jitter, servo
filter, then a hard clamp at its limit) is pessimistic at exactly that point: when the guard's command rides at the
limit, the jitter alone pushes the filtered command past the arm's clamp, which then overshoots like the old rate
limiter (the motion test's probe on the simulated arm: 17° of tracking error where the lag explains 4°, sometimes
still swinging after the motion stops, in two of three runs; the third tracked within 3.75°). Holding the
controller fixed at guard 20:

| the simulated arm | pass |
|---|---|
| clamps at 20, 2 ms jitter (the default) | 141 |
| clamps at 20, no jitter | 184 |
| follows the guard (no clamp of its own) | 183 |
| clamps at 25 (an arm with headroom over the datasheet) | 180 |
| guard 18 against an arm at 20 (a margin) | 124 |

And with an arm that does 25: guard 20 / 22 / 23 / 25 pass 180 / 187 / 187 / 190, so the guard can sit at what the
arm follows, with no margin below it. A margin below an arm that can't do more doesn't help either: 18 against
20 loses authority (124 against 141). Which of these rows the real arm is, `bouncer motion-test --probe` measures
(docs/lab-bringup-lite6.md, step 3): the 2.75 and 3 Hz strokes ask ~22 and ~27 rad/s², and the report compares each
segment's worst tracking error with what the lag alone explains.

The lag matters less: a real lag of 50 ms against the 40 the controller assumes takes 25/25 from 190 to 187. Fit it
(`bouncer fit-lag`) all the same.

The remaining failures at 20/20 are mostly walk-off (50); without the arm's jitter they fall to 7, so most of them
are the arm-model effect above. At 25/25: walk-off 6, off-band 2, period doubling 2.

Today's defaults (the JOOLA mount and the ball model with drag, 2026-12-18; `20261218-033504-ball-drag-joint-accel`):

| limit, rad/s² | 20 | 22 | 25 | 30 | guard 20, the arm following it |
|---|---|---|---|---|---|
| pass of 200 | 147 | 176 | 191 | 196 | 183 |

## 5. Bounds: what the controller works inside

Every limit between the ball and the arm, with what it protects and where its value comes from. None is checked on
the real arm yet (`docs/measurements-to-verify.md`); "sim" means a simulation study chose it. Positions are in the
Lite 6 base frame, whose direction in the cell is still in conflict (+x or +y into the case; that file, "Frames").

### Safety: what the guard enforces on every tick, in both backends

`bouncer/robot/guard.py` with `GuardConfig` (`bouncer/config.py`) and the paddle's limits (`bouncer/bounce/paddle.py`).
A pose outside the box or the tilt is clamped back; a pose the IK can't reach or that fails a margin is replaced by
"stay where you are", and the joint clamps bring the arm to a smooth stop.

| Bound | Value | Protects | Source |
|---|---|---|---|
| Face-centre box | ±0.10 m in x and y around the nominal point (0, 0.40, 0.25) m; 0.15 m below to 0.10 m above it | the cell and the arm: the face can't wander off whatever the controllers ask | chosen; the mirror's stroke is ~2.5 cm and the follow box 5.5 cm, so it never binds on the standard drops (0 runs) |
| Face tilt | 10° from +z | the ball's launch direction; a backstop behind the lateral controller's 6° | chosen |
| Joint speed | 180°/s per joint | the arm | Lite 6 datasheet |
| Joint acceleration | 20 rad/s² (`braking_acc`: never closes faster than it can stop) | the arm | Lite 6 datasheet (1145°/s²). Binds on joint 2 in almost every run (198/200); raise only to what `motion-test --probe` shows the arm follows (section 4, "Joint acceleration") |
| Wrist singularity | joint 5 at least 8° from 0 | the arm: joint speeds blow up near it | chosen |
| Joint limits | every joint at least 2° inside its range | the arm | chosen |
| Reach | wrist centre within 0.42 m of the shoulder (`reach_margin` 0) | the arm: keeps the elbow bent | UFACTORY's 440 mm reach less 2 cm (`scene.ARM`) |
| IK | 10 damped-least-squares iterations per tick, 0.1 mm / 0.1 mrad to count as solved | the arm: an unsolved pose is never streamed | chosen |

Around the guard, in the control and vision processes:

| Bound | Value | Protects | Where |
|---|---|---|---|
| Lost ball | no point for 250 ms: the episode ends, the paddle eases back to its park pose at 0.10 m/s and 10°/s | the arm: no chasing a ball that's gone | `LoopConfig.stale_track_s`, `park_speed`, `park_tilt_speed_deg` |
| Old points | a point older than 0.5 s on arrival is dropped | the predictor: stamps from a stalled sender | `bounce/ball_link.py` `MAX_AGE_S` |
| Bounce volume | ±0.30 m sideways, 0.15 m below to 1.0 m above the nominal face | the predictor: hands, sleeves, reflections and the ball being carried never reach it | `bounce/sender.py` `BounceVolume` |
| Release test | the ball 1 cm below its top, the fall fitting a free arc within 4 mm rms | the arm: a hand lowering the ball isn't taken for a drop | `PredictorConfig.release_drop`, `release_fit_rms_max` |
| Break | a point 5 cm off the current arc ends the flight (caught or knocked) | the arm: no mirror motion for a ball that isn't flying | `PredictorConfig.break_distance` |
| SDK errors | streaming stops after 5 non-zero SDK codes in a row | the arm | `Lite6Config.max_consecutive_errors` |
| Start move | Mode 0 at 15°/s, every joint within 0.5° of the start pose before streaming | the arm and the cell | `Lite6Config`; `lite6-check` previews the path against the cell's keep-out boxes first |

Not enforced while bouncing: the cell's keep-out boxes and floor (`workspace_bounds/bounds.yaml`, 5 cm margin) are
checked only on the start move's path by `lite6-check`. While bouncing, the face box above is what keeps the arm
near its working pose, which the envelope rules below place clear of the cell. The tool's keep-in box in
`bounds.yaml` isn't filled in yet.

### Performance: the controllers' own limits (sim-tuned, inside the safety bounds)

| Bound | Value | Why | Source |
|---|---|---|---|
| Working pose | face centre (0, 0.40, 0.25) m, handle at 45° | good joint margins and the least joint acceleration per unit of paddle acceleration | sim pose search (`scene.search_working_pose`), done before the JOOLA mount: recheck |
| Envelope rules for choosing it | elbow 10° inside its limits; joint 5 at least 20° from 0 and 10° inside ±124°; wrist centre within 0.42 m of the shoulder; face and flange outside 0.12 m of the base axis | margins the bounce stroke can't eat | `scene.ARM`; the standard drops report the worst margins (`min_margin`) |
| Target apex | 0.25 m above the contact height; a run passes with every apex of its last 3 s in 0.20-0.30 m | the cameras' view and the arm's stroke | chosen |
| Mirror gain | alpha_0 0.099 (the steady bounce for e_n 0.85, with drag), energy gain 0.6 per metre of apex error, alpha at most 0.30 | the stroke stays ~2.5 cm | `MirrorConfig`; e_n is a placeholder until measured |
| Assumed arm lag | 40 ms | the look-ahead | `MirrorConfig.tau_lag`; fit it with `fit-lag` |
| Shaper, vertical | 5 m/s² | the turn at a contact needs it (4 loses 7 drops to dead balls) | sim, with the earlier clamp mount (section 4, "The ladder") |
| Shaper, sideways | 0.5 m/s² per axis | sideways acceleration adds to the joints' load (1, 2, 5 m/s²: 82, 59, 2 against 106) | sim |
| Shaper, speed | 0.5 m/s per axis | the Lite 6's TCP speed limit | datasheet |
| Shaper, tilt | 1 rad/s² on each component of the face normal | | chosen |
| Follow box | the face centre follows the predicted impact point within 5.5 cm, at 0.25 m/s | | sim |
| Face tilt | ±6° per axis, 20°/s, frozen 70 ms before each predicted impact; first bounce level | the ball's sideways speed; never competing with the stroke at contact | sim (the ladder) |
| Drift integral | 0.3 rad of tilt per metre of impact drift per bounce | cancels a constant mount or table tilt | sim (10 drops more than the design notes' 0.15) |

Reported, not enforced: the TCP speed against 0.25 m/s (`scene.SPEED_PROBE`, a limit the lab may set; almost every
run passes it), and the clearance between the paddle and a 6 cm column above the face that the ball needs (21 mm
at the working pose with the JOOLA mount).
