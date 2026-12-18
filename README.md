# Lite 6 cell: stereo pick-and-place and ping-pong bouncing

One UFACTORY Lite 6 arm and two stereo cameras, with two tasks on the same foundations: **pick-and-place** (the arm
lifts a can out of a Pelican case and sets it down elsewhere; planned and simulated in MuJoCo so far) and **ping-pong
bouncing**. Stereo triangulation and arm motion live in shared, task-neutral layers, and each task sits on top of
them; [`CLAUDE.md`](CLAUDE.md) has the rules that keep it so, for Claude and for people. **Nothing about the real
arm or cell is verified yet**: [`docs/measurements-to-verify.md`](docs/measurements-to-verify.md) lists every
physical value the code assumes.

The bouncing task: a UFACTORY Lite 6 arm keeps a hand-dropped ping-pong ball bouncing on a paddle for 10 seconds or
more. The paddle
is a standard flat one, held by its handle in a light clamp on the flange. Two world-fixed Arducam B0332 global-shutter
cameras track the ball, and a mirror law moves the paddle against the ball's predicted height. Everything that
doesn't need the arm is built and tested at home (cameras, tracking, MuJoCo, the live loop) before one lab
weekend on the real arm.

The project started on the assumption of a UR5e, so the local folder and the plan file names still say `ur5e`.
The arm was then a UR10e (2026-12-14). **Since 2026-12-15 the simulation is built around a UFACTORY Lite 6**: it
is the sim's default arm, with a light handle clamp in place of the Hand-E (the Lite 6 carries 600 g; the Hand-E
alone weighs 1.07 kg), and a target shaper that keeps the paddle's motion inside the Lite 6's joint
acceleration limit. **Since 2026-12-16 the code is Lite 6 only and split into two processes** (a vision sender
and a 250 Hz control loop joined by local UDP); the same control loop drives the simulated arm and the real one.
**Since 2026-12-17 the code is one Python package, `bouncer`**, with one command line (`python -m bouncer`).
See `docs/architecture.md` and `docs/control-and-simulation.md`. `ARM.md` and the plans still describe the
UR10e; the record before the split is in `docs/history/sim-README-2026-12-15.md`.

## Where to start

| File | What it is |
|---|---|
| `CLAUDE.md` | How to work in this repository: the layers, where new code goes, the checks before a commit |
| `docs/measurements-to-verify.md` | Every physical value the code assumes, where it lives, and whether it is measured (none are yet) |
| `docs/architecture.md` | The software: processes, packages and layers, the ball link, time, threads, safety, testing |
| `docs/control-and-simulation.md` | The control code and the MuJoCo simulation it is tested in: how it works, how to run it, results |
| `docs/lab-bringup-lite6.md` | First day on the real arm, step by step |
| `docs/adr/0001-ros2-evaluation.md` | Why the bouncer doesn't run on ROS 2 (yet), and when to revisit |
| `docs/adr/0002-parallel-lanes.md` | Stereo, pick-and-place and bounce developed in parallel: three lanes on one `main` (proposed) |
| `docs/plans/2026-12-18-0020-feat-lite6-cell-plan.md` | The main plan: where the Lite 6 cell stands and the work by track |
| `docs/plans/2026-12-17-1200-refactor-parallel-lanes-phase0-plan.md` | Phase 0: what lands on `main` before the lanes start |
| `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md` | History: the plan from the UR arms (superseded) |
| `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md` | History: the simulation plan from the UR arms (superseded) |
| `ARM.md` | UR10e reference: hardware, kinematics, safety, ur_rtde/servoJ, simulation (not yet updated for the Lite 6) |
| `CAMERAS.md` | Camera reference and measured camera facts |
| `docs/plans/anipose-setup.md` | Stereo calibration procedure |
| `spike/README.md` | Camera, tracking and early MuJoCo scripts |
| `docs/lab-owner-request.md` | Draft questions for the lab arm's owner |

Plans and notes written before 2026-12-17 name files by their old paths (`sim/<name>.py`, `sim/results/`);
`docs/architecture.md` section 11 maps them to the package.

## Layout

- `bouncer/`: the package, in layers (`CLAUDE.md` section 2).
  - Shared modules at the top: paths, config, geometry, the MuJoCo scene, results.
  - Task-neutral layers: `robot/` (the arm contract, guard with task-supplied limits, tool, Lite 6 backend) and
    `vision/` (cameras, the detector contract and the ball detector, stereo tracker and still-object locate, bounce
    events, takes, tracker-to-base transform). Both still carry some bounce code (`CLAUDE.md` section 4).
  - The bounce task, `bounce/`: `control/` (predictor, mirror law, lateral controller, shaper, the 250 Hz loop),
    `sim/` (the MuJoCo simulation of the arm, paddle, ball and camera stream, with sweeps), the vision sender, the
    ball link between the two processes, the paddle as the arm's tool (`paddle.py`), and bounce's lab commands in
    `tools/`.
  - The pick-and-place task: `pickplace/` (the cell, the Lite 6 with the xArm Gripper and the can in MuJoCo; the
    planned and simulated pick).
  - `tools/`: lab and analysis commands any task can use, including the cell CAD meshes and viewer.
- `workspace_bounds/`: the cell: CAD (the cell's STEP, the transducer holder, Pelican's case shells), `bounds.yaml`
  and its generated meshes (`meshes/`, not in git).
- `tests/`: unit tests, no hardware needed.
- `results/`: result folders of sim studies and live runs, the evidence behind the defaults.
- `config/`: tuned, machine-specific settings (the detector's `detect_params.json`).
- `spike/`: experiments and demos (ball tests, replays, scene detection, the path-check demo); they import the
  package. Several still load the UR5e model.
- `third_party/mujoco_menagerie`: a Git submodule (MuJoCo Menagerie, for the Lite 6 model).

Not in this repository (kept locally): recorded takes (`runs/`), camera calibrations (`calib/`), SAM 2 weights
(`models/`), and the vendor manuals and papers (`docs/manuals/`, `docs/papers/`; `ARM.md` section 1 lists where to
get them). Documents refer to these paths as they are on the development machine.

## Setup

```bash
git clone --recurse-submodules <this repo>
python3.12 -m venv .venv
.venv/bin/pip install -e ".[control,dev]"        # numpy, MuJoCo, PyYAML, xArm SDK, pytest, ruff
.venv/bin/pip install opencv-python              # for --video, the tracker tests and the spike scripts
                                                 # (opencv-python-headless on a server)
.venv/bin/python -m pytest                       # unit tests, no hardware needed
.venv/bin/python -m bouncer sim --label try      # one simulated bounce episode on the Lite 6
.venv/bin/python -m bouncer pick-demo --check    # plan and simulate the pick-and-place once
.venv/bin/python -m bouncer                      # every command
```

`bouncer cell-meshes` needs OpenCascade's Python bindings (`pip install -e ".[cad]"`, cadquery-ocp; run on
2026-12-17 with cadquery-ocp 8.0.1.1 on Python 3.12). If there is no wheel for the control venv's Python, give it a
venv of its own.

The camera venv (`.venv-calib`, Python 3.12 with aniposelib and OpenCV 4) is set up as in
`docs/plans/anipose-setup.md`; add the package to it with `.venv-calib/bin/pip install -e ".[vision]"` (numpy and
cv2-enumerate-cameras, which finds the Arducams by USB port on Windows). On Windows `.venv/bin/python` is
`.venv\Scripts\python`.

Developed with Python 3.12-3.14, MuJoCo 4.1.0 and NumPy 2.5 on an Apple Silicon Mac, then on the lab machine's
Windows and WSL2. The Menagerie submodule is the whole repository; the package needs only `ufactory_lite6/` (the arm)
and `ufactory_xarm7/` (the gripper's `hand.xml`, for pick-and-place).

## Commands

Every command is `python -m bouncer <command>` (or `bouncer <command>` once installed); `--help` lists its options.
The commands are grouped by lane (`CLAUDE.md` section 7); a new one goes in its lane's group.

| Lane, and where it runs | Command | What it does |
|---|---|---|
| bounce: control process (`.venv`) | `live` | The 250 Hz control loop: ball points in over UDP, paddle poses to the Lite 6 or the simulated ghost arm |
|  | `motion-test` | A scripted paddle motion through the same loop, no ball (first motions, lag and acceleration probes) |
|  | `fit-lag` | The arm's lag from a cycle log, as config overrides |
| bounce: vision process (`.venv-calib`) | `send` | The vision sender: `send live` runs the tracker and sends its points; `send replay` plays a recorded take |
| bounce: simulation (`.venv`) | `sim` | One simulated bounce episode (`--view`, video) |
|  | `sweep` | Studies over the standard drops: `sweep dropset` is the regression test for the control path; `sweep levels` runs them from perfect ball data on an ideal arm up to the lab's camera latency |
|  | `r8-real` | The predictor on recorded real flights against the sim's camera model |
| stereo (`.venv-calib`) | `track` | The stereo tracker alone: window or `--headless`, takes, `--replay` of a saved take |
|  | `cam-check` | Both cameras side by side: frame rate, order, focus |
|  | `detect-tune` | Tune the ball detector's cutoffs (saved to `config/detect_params.json`) |
|  | `latency-check` | The cameras' glass-to-stamp latency, from screen flashes |
|  | `events` | Per-bounce events (impact, apex, drift) from a take |
|  | `fit-transform` | The tracker-to-base transform from paired points |
| pick-and-place (`.venv`) | `pick-scene` | The pick-and-place scene in the viewer, or `--check` (builds it, works the gripper, prints a few facts) |
|  | `pick-demo` | Plan the pick and place of the can and simulate it (viewer, or `--check` once headless) |
| any task: the arm and the cell (`.venv`) | `lite6-check` | Read-only checks of the real arm against the model (`--fake` for the test double) |
|  | `cell-view` | The cell exactly as the CAD draws it, from the generated meshes (`--render out.png` offscreen) |
|  | `cell-meshes` | Tessellate the cell CAD into `workspace_bounds/meshes/cell/` (needs the `cad` extra) |

## Development

```bash
.venv/bin/python -m pytest                                  # unit tests, the layering rules, the tracker golden test
.venv/bin/ruff check bouncer tests                          # lint (pyproject.toml); no reformatter
SIM_PROCS=16 .venv/bin/python -m bouncer sweep dropset      # the 200 standard drops: 147/200 at the defaults
.venv/bin/python -m bouncer pick-demo --check               # the pick ends 0.8 mm from its mark, no stray contacts
```

CI (`.github/workflows/ci.yml`) runs the first two on every push, and the last two when a file they depend on
changes (`.github/changed_jobs.py`). A change to the control path must also leave the 200 drops unchanged, drop by
drop (`sweep dropset --baseline results/<the latest regression folder>`). The layering rules (`CLAUDE.md` section 2;
the reasons in `docs/architecture.md` section 4) are checked by `tests/test_architecture.py`, with the debt not yet
cleared listed there (`KNOWN_DEBT`).

Work in parallel (stereo, pick-and-place and bounce at once, `docs/adr/0002-parallel-lanes.md`) uses one git
worktree per branch. What git doesn't hold can be shared by all of them, from the main checkout:

```bash
git worktree add ../bouncer-stereo -b stereo/<topic> main
export BOUNCER_DATA=$PWD BOUNCER_MENAGERIE=$PWD/third_party/mujoco_menagerie   # run in the main checkout
cd ../bouncer-stereo && $BOUNCER_DATA/.venv/bin/python -m bouncer sim --label try    # that worktree's code
```

`calib/`, `runs/` and the cell meshes then come from the main checkout, and the arm models from its submodule
(`bouncer/paths.py`). Run commands as `python -m bouncer` from the worktree's root: the `bouncer` console script
runs the checkout it was installed from. From WSL to a Windows interpreter, also set
`WSLENV=BOUNCER_DATA/p:BOUNCER_MENAGERIE/p`.

## License

MIT (see `LICENSE`), for this project's own code and documents. MuJoCo Menagerie keeps its own licenses (the UR
models and the Lite 6 model, from UFACTORY, are BSD-3-Clause).
