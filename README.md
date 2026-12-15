# UR10e ping-pong bouncer

A UR10e arm keeps a hand-dropped ping-pong ball bouncing on a paddle for 10 seconds or more. The paddle is a
standard flat one, held by its handle in a Robotiq Hand-E gripper. Two world-fixed Arducam B0332 global-shutter
cameras track the ball, and a mirror law moves the paddle against the ball's predicted height. Everything that
doesn't need the arm is built and tested at home (cameras, tracking, MuJoCo, the live loop) before one lab
weekend on the real arm.

The project started on the assumption of a UR5e, so the local folder and the plan file names still say `ur5e`.
The arm was then a UR10e (2026-12-14). **Since 2026-12-15 the simulation is built around a UFACTORY Lite 6**: it
is the sim's default arm, with a light handle clamp in place of the Hand-E (the Lite 6 carries 600 g; the Hand-E
alone weighs 1.07 kg), and a target shaper that keeps the paddle's motion inside the Lite 6's joint
acceleration limit. See `sim/README.md`, "Lite 6", for what that changed and what it showed. `ARM.md` and the
plans still describe the UR10e.

## Where to start

| File | What it is |
|---|---|
| `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md` | The main plan: requirements, gates and dated status |
| `sim/README.md` | The MuJoCo bounce simulation: how to run it and every result with its folder |
| `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md` | The simulation plan |
| `ARM.md` | UR10e reference: hardware, kinematics, safety, ur_rtde/servoJ, simulation (not yet updated for the Lite 6) |
| `CAMERAS.md` | Camera reference and measured camera facts |
| `docs/plans/anipose-setup.md` | Stereo calibration procedure |
| `spike/README.md` | Camera, tracking and early MuJoCo scripts |
| `docs/lab-owner-request.md` | Draft questions for the lab arm's owner |

## Layout

- `sim/`: MuJoCo simulation of the arm, paddle, ball, camera stream and controller (mirror law), with sweeps,
  stored parameter sets (`sim/params/`), result folders (`sim/results/`) and tests (`sim/tests/`).
- `spike/`: camera capture, ball detection, stereo tracking (`track3d.py`), bounce events (`events.py`), replays
  and the path-check demo. These scripts still load the UR5e model.
- `third_party/mujoco_menagerie`: a Git submodule (MuJoCo Menagerie, for the Lite 6, UR10e and UR5e models).

Not in this repository (kept locally): recorded takes (`runs/`), camera calibrations (`calib/`), SAM 2 weights
(`models/`), and the vendor manuals and papers (`docs/manuals/`, `docs/papers/`; `ARM.md` section 1 lists where to
get them). Documents refer to these paths as they are on the development machine.

## Setup

```bash
git clone --recurse-submodules <this repo>
python3.12 -m venv .venv
.venv/bin/pip install mujoco numpy pytest opencv-python matplotlib   # ultralytics too, for the SAM 2 detector
.venv/bin/python -m pytest sim/tests          # 127 tests, one marked as an expected failure
.venv/bin/python -m sim.run --headless        # one nominal bounce run on the Lite 6
.venv/bin/python -m sim.run --headless --arm ur10e   # ... on the UR10e setup the controller was tuned on
```

Developed with Python 3.12, MuJoCo 4.1.0 and NumPy 2.5 on an Apple Silicon Mac. The Menagerie submodule is the
whole repository; the sim needs only `ufactory_lite6/` and `universal_robots_ur10e/` (and `universal_robots_ur5e/`
for earlier results).

## License

MIT (see `LICENSE`), for this project's own code and documents. MuJoCo Menagerie keeps its own licenses (the UR
models and the Lite 6 model, from UFACTORY, are BSD-3-Clause).
