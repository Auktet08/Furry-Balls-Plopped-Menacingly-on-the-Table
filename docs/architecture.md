# Architecture

How the bouncer's software is split, what crosses each boundary, and why. The control law itself (predictor,
mirror law, lateral controller, shaper, guard) and its results are in `docs/control-and-simulation.md`; the choice
not to use ROS 2 is `docs/adr/0001-ros2-evaluation.md`.

## 1. What limits the design

One UFACTORY Lite 6 with a paddle, two Arducam B0332 global-shutter cameras (USB 2.0, MJPG, ~105-121 fps at 800x600)
and one Windows laptop. A hand-dropped ball is kept bouncing for 10 s.

Two things decide the pass rate in simulation, and so decide the design:

- **Latency from the ball to the arm.** Every millisecond between the camera's exposure and the arm's response is
  look-ahead the predictor has to make up. Around the operating point the sim loses one to two and a half drops of
  200 per millisecond of camera latency (section 3).
- **Joint acceleration** (the Lite 6's datasheet 20 rad/s²): handled inside the control process by the shaper and the
  guard, not by the architecture.

So the hot path (camera to arm) has no middleware, no allocation per control tick, and nothing slow on any thread
it passes through. Everything else (windows, recording, analysis) hangs off it and may be slow.

## 2. Processes and machines

```
 Windows laptop
 +-- vision process: python -m bouncer send live  (.venv-calib: OpenCV 4.x, aniposelib) -------------------------+
 |  camA reader thread: read -> stamp -> gray -> detect --+                                                      |
 |  camB reader thread: read -> stamp -> gray -> detect --+-> queue -> tracking thread: pair (camB interpolated  |
 |                                                                   to camA's stamp, stamp offset, aliases)     |
 |                                                                   -> triangulate -> base frame -> volume      |
 |                                                                   -> UDP send (first listener), then takes    |
 |  delay-search thread: camB's stamp offset from copies of the detections, until it locks                       |
 |  main thread: preview window (reads snapshots; keys -> pipeline commands) or the headless status loop         |
 +---------------------------------------------------------------------------------------------------------------+
            | UDP, one 48-byte datagram per point (bouncer/bounce/ball_link.py, version 2)
            v
 +-- control process: python -m bouncer live  (.venv: MuJoCo, xArm SDK) -----------------------------------------+
 |  one thread, 250 Hz fixed schedule: drain points -> predictor -> mirror (z) + lateral (xy, tilt) -> shaper    |
 |  -> backend: guard (box, tilt, IK, joint limits) -> Lite 6 (xArm SDK Mode 1) | simulated arm (ghost)          |
 +---------------------------------------------------------------------------------------------------------------+
            | TCP, Ethernet (xArm SDK: set_servo_angle_j out, 100 Hz real-time report back)
            v
       Lite 6 controller
```

Two processes, not one: the vision side needs OpenCV 4 and aniposelib (which pins OpenCV below 5) and spends its
time in camera threads and a GUI; the control side needs a quiet interpreter with its garbage collector off during
play. A crash in one doesn't take the other down: the control process parks the paddle when points stop
(`stale_track_s`), and the vision process never waits on the control process (fire-and-forget UDP).

Where each process runs:

| Option | Vision | Control | Link | Notes |
|---|---|---|---|---|
| **A (recommended)** | Windows | Windows | `127.0.0.1` | One `perf_counter` clock (QPC), no virtual network. Both venvs exist on the Windows copy. |
| B | Windows | WSL2 | WSL mirrored networking: `127.0.0.1`; NAT mode: `send --host <WSL address>` and `live --bind 0.0.0.0` | Two clocks: link version 2 maps the vision process's stamps onto the control clock (section 5). |
| C (sim at home) | replay of a take (`send replay`) | any | `127.0.0.1` | No cameras; the take's points are re-stamped onto the current clock. |

## 3. Latency budget (800x600, 2 ms exposure)

| Stage | Typical | Source |
|---|---|---|
| Exposure to frame stamp (USB, MJPG decode, driver) | ~40 ms | CAMERAS.md, `bouncer latency-check` (screen flashes) |
| Detection in the reader thread | ~0.5 ms | CAMERAS.md (brightness detector) |
| Pairing wait: camB's frame one interval past camA's stamp must arrive (alias candidate +1) | 1-2 camB frames, ~12-16 ms on average | `bouncer/vision/stereo.py` (Tracker3D) |
| Window loop (before this refactor only) | 2.5 ms + half the drawing time on average, 5 ms + drawing at worst | `cv2.waitKey(5)` per loop iteration |
| Triangulation, transform, UDP send | < 0.1 ms | `Stereo` ~0.03 ms per candidate |
| Control tick (250 Hz) | 0-4 ms | `ControlLoop.run` |
| Arm: dead time + servo filter | ~40 ms (assumed; fitted in the lab with `bouncer fit-lag`) | `ArmResponseConfig.lag` |

The camera-mode choice (`results/20261216-220220-camera-mode-choice`) gave the sim each mode's glass-to-stamp
latency only. With the pairing wait added (1.5 camB frame intervals at each mode's measured rate) and, for 800x600,
an estimated 5 ms for the old window loop (`results/20261216-223507-vision-pipeline-latency`; guard and simulated arm
at 20 rad/s², the branch defaults otherwise):

| Mode | Glass-to-stamp only | + pairing wait | + pairing + 5 ms window loop |
|---|---|---|---|
| 800x600, 94 fps | 113/200 (43 ms) | 71/200 (59 ms) | 58/200 (64 ms) |
| 1280x800, 101 fps | 85/200 (60 ms) | 56/200 (75 ms) | |
| 640x480, 82 fps | 64/200 (41 ms) | 21/200 (59 ms) | |

800x600 stays the best mode, but the live path as it was is worth roughly 58/200 in the sim, not 113. Taking the
tracker off the window loop (this refactor) is worth about 13 of those drops; the pairing wait, about 40. The wait
comes from trying camB one frame late as well as on time (the stamp-alias candidate): a point can't leave until
camB's next frame is in. Whether that candidate earns its frame of latency on real takes is the next question for
the tracker (not changed here).

The vision process now reports each point's age at send (frame stamp to UDP send: the pairing wait and the
processing), so the lab measures that row instead of estimating it. The sim's `camera.latency` should be the
glass-to-stamp latency plus that age.

## 4. Packages and layers

```
bouncer/
  config.py        settings every task shares (GuardConfig, Lite6Config) and their strict JSON round-trip
  geometry.py      Pose (any tool's TCP), PaddlePose, rotations, small helpers             pure
  scene.py         MuJoCo model of arm, clamp, paddle and ball; FK, IK, envelope, start pose  MuJoCo, no I/O
  results.py       result folders and JSON helpers                                         files
  robot/           the arm (task-neutral layer)
    backend.py     ArmBackend protocol (send_tcp_pose; send_pose_guarded, bounce's adapter), ArmFeedback   pure
    guard.py       GuardLimits (the task's box and tool-axis limit); PoseGuard: limits, IK, singularity and
                   joint-limit checks, joint speed/acceleration clamps
    tool.py        Tool: what is on the flange (TCP offset, payload)                       pure
    lite6.py       Lite6Backend (xArm SDK, Mode 1): takes a Tool and the task's GuardLimits  hardware
    fake_xarm.py   a test double of the SDK, used by the tests and `lite6-check --fake`
  vision/          the cameras and the stereo tracker (task-neutral layer)
    camera.py      find, open and read the Arducams (reader threads, stamps)               hardware
    detector.py    Detector protocol; the brightness ball detector                          pure (OpenCV)
    stereo.py      Stereo (DLT + reprojection, locate_static for a still object), Tracker3D, DelayLock and the
                   delay search                                                             pure (OpenCV, aniposelib)
    events.py      per-bounce events from the 3D track                                      pure
    transform.py   tracker-to-base transform, Kabsch fit                                    pure
    pipeline.py    TrackingPipeline: the tracking thread, its listeners, the caller's event finder   threads
    takes.py       take recording (track.csv, raw detections, events, video), summaries, offline replay
    track_file.py  a take's accepted points from track.csv, without OpenCV                  files
    preview.py     the window: views, status lines, keys                                    GUI
    live.py        cameras + pipeline + preview or headless loop (+ takes), used by `send live` and `track`;
                   LiveTracker takes its detector and event finder from the caller
  bounce/          the bounce task
    config.py      bounce's settings: ControlConfig (the control process), RunConfig (one simulated episode)
    paddle.py      the paddle as the arm's tool: its GuardLimits and its Tool, for both backends
    ball_link.py   the vision -> control contract (packet, sender, receiver, clock mapping)   network
    sender.py      the vision process's command line: bounce volume, UDP sender, replay
    control/       the control process
      ballistics, predictor, mirror, lateral, shaper                                       pure
      loop.py      ControlLoop: one tick, the fixed-rate run; backend, ball source and clock are injected   pure
      realtime.py  RealClock, process priority                                             OS
      cycle_log.py per-tick log, preallocated                                              files at the end
      live.py      the command line: UDP source, real clock, backend choice, ghost viewer   wiring
    sim/           the simulator: world, simulated camera, impact law, arm response model, sim backend,
                   one episode (run.py), studies over the standard drops (sweep.py)
    tools/         bounce's lab commands: motion_test, fit_lag, r8_real
  pickplace/       the pick-and-place task (sim only so far)
    scene.py       MuJoCo cell (CAD dimensions), Lite 6 + xArm Gripper, the can; `bouncer pick-scene`
    demo.py        IK, straight tool lines, cell checks at every pose, then the physics run; `bouncer pick-demo`
  tools/           lab and analysis commands any task can use: lite6_check, fit_transform, latency_check,
                   cam_check, detect_tune, cell_meshes (the cell CAD tessellated; OpenCascade),
                   cell_view (the cell as the CAD draws it)
tests/             unit tests, the architecture rules, the tracker equivalence test
results/           result folders (sim studies, live runs): the evidence behind every default
config/            tuned, machine-specific settings (detector cutoffs)
spike/             experiments and demos; they import the package, nothing imports them
workspace_bounds/  the cell: CAD, bounds.yaml, generated meshes (meshes/, not in git)
```

Two tasks share the arm and the cameras: bounce (`bounce/`) and pick-and-place (`pickplace/`). They sit
on `robot/`, `vision/` and the shared modules, and never import each other; what both need moves down a layer.
`robot/` and `vision/` were written for the bounce task. Since phase 0's U5 their interfaces take any task's
pose, tool and guard limits, and the tracker takes its detector and event finder from its caller (section 5); what
still assumes bounce (the paddle adapter, the ball detector and events living in `vision/`, the guard's box settings
in `GuardConfig`) is listed with its targets in `CLAUDE.md` section 4. Pick-and-place doesn't use them yet.

The import rules are listed once, in `CLAUDE.md` section 2, and `tests/test_architecture.py` checks them (it reads
every module's imports with `ast`). Why each one holds, by its number there:

1. **Shared modules import no subpackage**, so either process can import them without pulling in the other's code.
2. **`robot/` and `vision/` import no task**: the two processes share only the shared modules, and the simulator
   depends on the arm side, not the other way round. Using nothing bounce-only from the shared modules is what makes
   them usable by pick-and-place.
3. **The tasks never import each other**: what both need moves down a layer, so each task can change without
   breaking the other (`docs/adr/0002-parallel-lanes.md`: each is a lane of its own).
4. **The controller is pure**: the same code runs in the simulator and against the real arm, and its tests need no
   hardware, sockets or MuJoCo.
5. **Tools import no task, and nothing imports a tool**: a command for one task belongs to it, so a lane owns all
   of its code; tools are the top of the stack.
6. **The xArm SDK, aniposelib and OpenCascade only inside functions**: the simulator, the tests and `--help` run on
   machines without them (aniposelib pins OpenCV below 5, so it lives in the calibration venv only). MuJoCo and
   OpenCV are needed by every module that imports them, so they come in at module level.
7. **No `tests/`, `spike/`, `sys.path` or loading by path**: the package imports on its own, the same way everywhere.
8. **Only `paths.py` works out file locations** (`__file__`): a module can move inside the package without losing
   its data.

Rules 2 and 5 are not met yet. Their known violations are listed in the test (`KNOWN_DEBT`, the debt ratchet): a new
one fails, and a fixed one must come off the list, so the code can only move toward the rules.

The single-writer rule for the control state (which module owns which state, and when it resets) is in
`bouncer/bounce/control/loop.py`'s docstring.

## 5. Contracts

**The arm** (`bouncer/robot/backend.py`), what every backend promises a task; `tests/test_arm_backend_contract.py`
runs the same suite against the simulated arm and the Lite 6 backend on the fake SDK.

- `send_tcp_pose(pose, dt) -> ArmFeedback`: `pose` is a `geometry.Pose`, the TCP's position (base frame, m) and
  rotation (columns: the TCP's x, y, z axes; z is the tool axis). The guard clamps it into the task's `GuardLimits`
  (a box for the TCP, and a cone for the tool axis around a reference direction), solves the IK, rejects unsafe
  solutions and limits each joint step; the feedback carries the streamed joint target, the arm's latest angles,
  the guard's flags and the backend's status code.
- `send_pose_guarded(paddle_pose, dt)`: the bounce task's call. A `PaddlePose` has the members the guard reads
  (`position`, `tool_axis`, `heading`, `with_position`, `with_tool_axis`), so it goes through `send_tcp_pose` as it
  is, with the bounce code's arithmetic unchanged.
- `shutdown()`: stop the arm; safe twice.
- The task supplies its `GuardLimits` and, for the real arm, its `Tool` (TCP offset in the flange frame, payload):
  bounce builds both in `bouncer/bounce/paddle.py`.

**The tracker** (`bouncer/vision/`), what it promises a task; `tests/test_vision_contracts.py` checks it on the
synthetic stereo rig.

- A detector meets `vision/detector.py` `Detector`: `detector(gray) -> (detection or None, mask)`, a detection
  having `u, v` (px), and `set_background(gray or None)`. `LiveTracker` takes a factory for one per camera.
- `TrackingPipeline(..., events=factory)`: the task's event finder, `add(t, p) -> [event dicts with "type", "t"]`,
  fed every accepted point; its events go to takes and to `snapshot()["last_events"]`. None: no events.
- `Stereo.locate_static(uvs_a, uvs_b) -> StaticFix`: a still object from any number of each camera's frames, with
  no time sync (each camera's median point, triangulated): the point, its reprojection error, the counts used, and
  each camera's spread (how far its detections wander; large means the object moved).

**Ball link, version 2** (`bouncer/bounce/ball_link.py`), one UDP datagram per accepted 3D point, little-endian,
48 bytes:

| Field | Type | Meaning |
|---|---|---|
| magic | 2 bytes | `b"BL"` |
| version | u16 | 2 |
| seq | u32 | counts every point sent; gaps are lost packets |
| t_cap | f64 | capture time on the **sender's** `perf_counter` clock, measured latency already taken off, s |
| t_send | f64 | when the packet was sent, same clock, s |
| x, y, z | 3 x f64 | ball centre in the Lite 6 base frame (z up), m |

The receiver keeps the smallest (arrival - t_send) seen over the last ~5 s as the offset between the two clocks
(that sample had the least queueing; on one machine the offset is the loopback transit, tens of microseconds) and
hands the control loop `t_cap + offset`. A point older than `max_age_s` (0.5 s) on arrival is dropped and counted.
Version 1 packets (no send time) are refused and counted, so an old sender can't feed stamps from another clock.

**Files**

`calib/` and `runs/` are under `$BOUNCER_DATA` when it is set, and in the checkout otherwise (`bouncer/paths.py`),
so every worktree can read the same calibrations and takes.

| File | Written by | Read by |
|---|---|---|
| `results/<stamp>-<label>/config.json` (RunConfig) | every sim run and live run | `--config`; unknown keys are an error |
| `calib/<session>/calibration.toml`, `world_frame.npz` | the anipose calibration (`docs/plans/anipose-setup.md`) | `bouncer.vision.stereo.load_calib` |
| `calib/tracker_to_base.json` (R, t, source, rms) | `bouncer fit-transform` | `send --transform`; refused if R is not a rotation |
| `runs/<stamp>-track3d-<label>/` (track.csv, camA/camB.npz, events.jsonl, report.json, video) | `track` / `send live` takes | `send replay`, `fit-transform --median`, `r8-real`, analysis scripts |
| `results/<stamp>-live-<backend>/cycles.npz` | the control loop | `fit-lag` |
| `config/detect_params.json` | `bouncer detect-tune` | the detector |

## 6. Time

Each process stamps with `time.perf_counter` (monotonic; QPC on Windows, CLOCK_MONOTONIC on Linux). A frame is
stamped in its reader thread when the driver hands it over; `send --stamp-latency-ms` takes the measured
glass-to-stamp latency off before sending, so `t_cap` estimates the exposure. The control process works only on its
own clock: link version 2 moves every stamp onto it on arrival. The cycle log and summaries use the control clock.

## 7. Threads and lifecycle

Vision process (`bouncer/vision/pipeline.py`): two camera reader threads (read, stamp, detect: they never block on
anything but the driver), one tracking thread (the only thread that touches the tracker, the delay lock, the bounce
events and the take; listeners run on it in order, the UDP sender first), one delay-search thread (every 0.5 s until
the lock, on copies of the detections; the tracking thread installs its verdict, so the search never stalls a point),
the main thread (the preview window, or with `--headless` a status line every 2 s), and one writer thread per camera
while a take records video. Other threads change the tracker's state only through commands on the tracking thread's
queue, in order with the detections, so a take holds exactly what came between its start and stop. If the tracking
thread fails, the main loop sees it and exits. Start-up: open both cameras, then start the pipeline, then the window.
Shut-down in reverse (a take still recording is saved), always through `finally`.

Control process: one thread. Start-up: bind the UDP port (fails before the arm moves if it is taken), connect the
backend (the Lite 6's slow move to the start pose, then Mode 1), discard the points that queued meanwhile, run.
`ControlLoop.run` always calls `backend.shutdown()` (state 4) and writes the cycle log, whatever ends it.

## 8. Safety (software side; the e-stop is the backstop)

- Guard on every target: the task's workspace box and tool-axis limit (bounce's: a box around the nominal face and
  a tilt from +z, `bounce/paddle.py`), IK with joint-limit and singularity margins, joint speed and acceleration
  limits (`robot/guard.py`).
- The Lite 6 backend stops the arm on repeated SDK errors, a controller error, a stopped or paused state, or a target
  far from the reported angles (`robot/lite6.py`).
- Stale track (no point for 250 ms): the episode ends and the paddle eases to its park pose.
- Late ticks: whole missed periods are skipped, never replayed back to back.
- Stamps: points from another clock, or older than 0.5 s, never reach the predictor (link version 2).

## 9. Configuration

Bounce's control and simulation: `bouncer/bounce/config.py`, one dataclass tree; every run saves its `config.json`, and
`--config` / `--set PATH=VALUE` load and override it. Shared with every task (`bouncer/config.py`): the guard
(`GuardConfig`; its box and tilt fields are bounce's, turned into `GuardLimits` by `bounce/paddle.py`), the arm
connection (`Lite6Config`: IP, start speed, payload; the payload is the paddle's, put into its `Tool` the same way)
and the JSON machinery. Vision: camera
mode, exposure and the camera port keys in `bouncer/vision/camera.py` (machine-specific: re-run `bouncer cam-check` after
moving a camera), detector cutoffs in `config/detect_params.json`, tracker constants in `bouncer/vision/stereo.py`,
the bounce volume and stamp latency as `send` options.

Logging: library modules log through `logging.getLogger(__name__)`; `bouncer <command>` sets up logging once (INFO and
up, on stderr), and a command's own results (status lines, summaries) are printed on stdout.

## 10. Testing

- `python -m pytest` runs every unit test without hardware: control modules, guard, Lite 6 backend against the fake
  SDK, the arm and tracker contracts (section 5), ball link over a real socket with two clocks, the tracking pipeline
  with fake cameras, tracker equivalence, the layering rules.
- The standard 200 drops (`python -m bouncer sweep dropset`) are the acceptance test for anything that touches the
  control path: a structural change must leave every drop's outcome unchanged.
- Hardware steps, in order, are `docs/lab-bringup-lite6.md`.
- `python -m bouncer pick-demo --check` plans and simulates the pick-and-place once (~6 s); the can should end on
  its mark (0.8 mm off on 2026-12-17) with no contacts but gripper-can and can-plate. It exits 1 if the can ends
  more than 5 mm from the mark, 2 mm off standing on the plate or 2 deg from upright (`CHECK_*` in
  `pickplace/demo.py`, simulation tolerances), or if anything else touched.
- CI (`.github/workflows/ci.yml`) runs ruff and pytest on Python 3.12 and 3.14 on every push and pull request,
  with only the Lite 6 and xArm 7 (gripper) folders of the menagerie submodule. Two more jobs run only when what
  they check could have changed: `pick-demo --check`, and the 200 drops against the baseline named in the workflow
  (`BASELINE`, with MuJoCo and NumPy pinned to the versions that made it, and NumPy and its OpenBLAS held to the
  lab machine's AVX2 routines: on a CPU with AVX-512 their routines differ in the last digits, which a drop grows). A first job lists the changed files and
  `.github/changed_jobs.py` picks the jobs: pick-and-place, `robot/`, the shared modules, the cell or the menagerie
  pin for the first; bounce, `robot/`, the shared modules, the cell or the pin for the second; CI or
  `pyproject.toml` for both. `tests/test_ci_paths.py` follows the imports from each job's command (and the files it
  reads through `paths`) and fails if a pattern misses one. All jobs are in one workflow, so a skipped job still
  reports as passed and can't block a merge. The drop-set job keeps its result folder as a download.

## 11. Where the old files went

Documents written before this layout (the plans, `docs/history/`, CAMERAS.md's older notes) name the old paths.

| Old | New |
|---|---|
| `sim/config.py`, `geometry.py`, `scene.py` | `bouncer/` (same names) |
| `sim/ball_link.py` | `bouncer/bounce/ball_link.py` |
| `sim/ballistics.py`, `predictor.py`, `mirror.py`, `shaper.py`, `realtime.py`, `cycle_log.py` | `bouncer/bounce/control/` (same names) |
| `sim/controller.py` | `bouncer/bounce/control/lateral.py` |
| `sim/live.py` | `bouncer/bounce/control/loop.py` (`ControlLoop`) and `bouncer/bounce/control/live.py` (the command line: `bouncer live`) |
| `sim/backend.py`, `guard.py` | `bouncer/robot/` (same names) |
| `sim/lite6_backend.py` | `bouncer/robot/lite6.py` |
| `sim/tests/fake_xarm.py` | `bouncer/robot/fake_xarm.py` |
| `sim/live_send.py` | `bouncer/bounce/sender.py` (`bouncer send`) |
| `sim/calibration.py` | `bouncer/vision/transform.py` |
| `sim/world.py`, `camera.py`, `impact.py`, `command_path.py`, `run.py`, `sweep.py` | `bouncer/bounce/sim/` (same names; `bouncer sim`, `bouncer sweep`) |
| `sim/sim_backend.py` | `bouncer/bounce/sim/backend.py` |
| `sim/lite6_check.py`, `fit_transform.py` | `bouncer/tools/` (same names; `bouncer lite6-check`, `fit-transform`) |
| `sim/motion_test.py`, `fit_lag.py`, `r8_real.py` | `bouncer/bounce/tools/` (same names; `bouncer motion-test`, `fit-lag`, `r8-real`) |
| `sim/results/` | `results/` |
| `sim/tests/` | `tests/` |
| `sim/README.md` | `docs/control-and-simulation.md` |
| `python -m sim.<module> ...` | `python -m bouncer <command> ...` |
| `pickplace/scene.py`, `demo.py` (2026-12-17, made on `refactor/arch-combined`) | `bouncer/pickplace/` (same names; `bouncer pick-scene`, `pick-demo`) |
| `pickplace/cad_meshes.py`, `cad_scene.py` | `bouncer/tools/cell_meshes.py`, `cell_view.py` (`bouncer cell-meshes`, `cell-view`) |
| `pickplace/meshes/cell/` | `workspace_bounds/meshes/cell/` (generated, not in git) |
| `bouncer/control/`, `bouncer/sim/` (2026-12-17, phase 0 U3) | `bouncer/bounce/control/`, `bouncer/bounce/sim/` (same names; commands unchanged) |
| `bouncer/ball_link.py`, `bouncer/vision/sender.py` (U3) | `bouncer/bounce/ball_link.py`, `bouncer/bounce/sender.py` |
| `bouncer/tools/motion_test.py`, `fit_lag.py`, `r8_real.py` (U3) | `bouncer/bounce/tools/` (same names) |
| `take_points` in `bouncer/vision/sender.py` (U3) | `bouncer/vision/track_file.py` |
| The bounce settings in `bouncer/config.py` (U3) | `bouncer/bounce/config.py` (same class names; saved configs unchanged) |

## 12. Lanes

Three lanes develop at the same time on one `main` (`docs/adr/0002-parallel-lanes.md`). How to work in them is
`CLAUDE.md` section 7, and each lane's directory has a `CLAUDE.md` with its scope, its check and its open debt. This
section says where each lane sits in the design above. A lane adds to its own part here.

### Stereo: `bouncer/vision/`

The task-neutral tracker both tasks use (section 5): the `Detector` protocol, the event finder its caller passes
in, `Stereo.locate_static` for a still object, and the tracker-to-base transform. The latency budget (section 3),
time (section 6) and the threads (section 7) are its constraints. Its evidence is the tracker golden test, the
synthetic stereo rig and the vision contracts (section 10). It also looks after the camera commands in
`bouncer/tools/`.

### Pick-and-place: `bouncer/pickplace/`

Simulation only, with its own scene and IK (section 4). It is to move onto `robot/` (point-to-point moves and the
gripper, added to the `ArmBackend` contract of section 5) and to locate the can with `Stereo.locate_static`. Its
evidence is `pick-demo --check` (section 10).

### Bounce: `bouncer/bounce/`

The two processes (section 2) and the latency budget they share (section 3), the control loop and the simulator.
It drives `robot/` through `send_pose_guarded`, the `PaddlePose` adapter it is to remove (section 5). Its evidence is
the 200 standard drops, unchanged drop by drop (section 10).

### No lane: `robot/`, the shared modules, the tools for any task

Changed only through `shared/` branches that pass all three lanes' checks. The arm's contract is in section 5 and
the guard in section 8.
