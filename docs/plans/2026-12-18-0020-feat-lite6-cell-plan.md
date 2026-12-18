---
title: The Lite 6 cell - Plan
type: feat
date: 2026-12-18
supersedes: 2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md (UR arms), 2026-12-13-2101-feat-mujoco-bounce-sim-plan.md (UR arms)
---

# The Lite 6 cell - Plan

## Goal

One UFACTORY Lite 6, one cell, two stereo cameras. Two tasks on shared layers: **stereo pick-and-place first, then
ping-pong bouncing.** Before any work, read `CLAUDE.md` (layers, where code goes, checks, what never to run).

## Where things stand (2026-12-18)

- **Real arm: nothing verified.** No command has run on it. Every frame, size, mass and pose is from CAD, a
  datasheet or a guess (`docs/measurements-to-verify.md`). The base frame's direction is in conflict: +x into the
  case (`pickplace/scene.py`) or +y (`bounds.yaml`, bounce, `lite6-check`).
- **Code:** one package. Bounce lives in `bouncer/bounce/`, pick-and-place in `bouncer/pickplace/`, and the
  shared layers in `bouncer/robot/` and `bouncer/vision/`. Phase 0 units U1–U5 are done
  (`2026-12-17-1200-refactor-parallel-lanes-phase0-plan.md`).
- **Cameras:** two Arducams on native Windows, 120.6 fps each; about 40 ms from the glass to the stamp at 800x600.
  WSL sees no camera: run the Windows venv's python from WSL.
- **Pick-and-place, in simulation:** `pick-demo --check` puts the can 0.8 mm from its mark. It has its own
  `Kinematics` in `pickplace/demo.py`. `robot/` has no point-to-point moves or gripper yet.
- **Bounce, in simulation** (the JOOLA mount, the ball model with drag; 2026-12-18): 147/200 standard drops at the
  datasheet's 20 rad/s² joint acceleration, 191 at 25, 196 at 30 (`results/20261218-032655-ball-drag-regression`,
  `-033504-ball-drag-joint-accel`; `docs/control-and-simulation.md` section 4). Most failures at 20 are walk-offs,
  much of it from the simulated arm's ±2 ms jitter. With perfect ball data the controller keeps 200/200 on an ideal
  arm and 190 on the simulated Lite 6; at the measured 55 ms camera latency, 111 (`bouncer sweep levels`,
  `2026-12-18-0215-feat-bounce-sim-levels-plan.md`). The real ball's drag is unmeasured and the sources disagree
  (`docs/measurements-to-verify.md`, "Ball drag"). **Paddle restitution has never been measured:** `e_n` 0.85 is a
  placeholder.

## Work, by track

Each item is one branch off `main`, merged before the next item in the same track. "Done" is the acceptance test.

### A. Finish phase 0 (serial, on `main`)

1. **U6, CI checks by path.** Spec: phase 0 plan, U6. Done when a docs-only change skips the pick-demo and
   drop-set jobs and can still merge, and a change in `robot/` runs both. Pushing needs the user's go-ahead.
   Pushed 2026-12-18 (the phase 0 plan's progress table): CI's drop set matches the lab machine drop by drop. Not
   yet shown on GitHub: a docs-only change skipping both jobs.
2. **U7, lane rules.** Spec: phase 0 plan, U7. Add a `CLAUDE.md` in `bouncer/bounce/`, `bouncer/pickplace/` and
   `bouncer/vision/`. Done when `pytest` and `ruff` pass. Done 2026-12-18 (the phase 0 plan's progress table).

### B. At the arm (the user runs it; an agent only prepares)

Follow `docs/lab-bringup-lite6.md`, steps 0–6. Outputs, each into `docs/measurements-to-verify.md` with a date and
method:
- the base frame's direction (settles +x against +y) and the cell's dimensions;
- `control.guard.qdd_max`, from `motion-test --probe`, run three times per value;
- the arm's lag, from `fit-lag`;
- the camera-to-base transform (`fit-transform`);
- paddle restitution `e_n` and `e_t`: drops onto the paddle held as the arm holds it (not in the checklist yet;
  add it as a step).

### C. Pick-and-place (`bouncer/pickplace/`; changes in `robot/` go in as shared PRs)

1. Point-to-point moves and the gripper in `robot/` against `ArmBackend`, with the fake SDK extended to match.
   Done when the backend contract tests cover them on both backends.
2. Replace the `Kinematics` in `pickplace/demo.py` with `robot/`. Done when `pick-demo --check` is unchanged.
3. Take the can's position from `Stereo.locate_static`.

### D. Stereo (`bouncer/vision/`)

1. Bring the calibration scripts (`record_calib.py`, `run_calib.py`, `desk_frame.py`, in the git-ignored `calib/`)
   into the package as commands.
2. A camera-to-base procedure that doesn't need the paddle (replacing the paddle target in `fit_transform`).
3. A shared PR that moves the ball detector and bounce events into `bouncer/bounce/`.

### E. Bounce (`bouncer/bounce/`)

1. **Restitution sensitivity**, with no change to the defaults: run the standard drops at `e_n` 0.80, 0.85, 0.88
   and 0.92, using `sweep compare` with `--variant NAME "physics.e_n=…"`. Done when a result folder holds the four
   pass rates.
2. Trace the 10-drop gap at 20 rad/s² between the current code with no guard clamp (146) and the code before the
   refactor (156), mostly walk-offs in both.
3. Set the simulated camera latency to the measured value (25 ms default, about 40 ms measured plus pairing). This
   changes behaviour, so it needs a result folder. Level L4 already runs the drops at 55 ms: 111/200, and 179 at
   30 rad/s² (`2026-12-18-0215-feat-bounce-sim-levels-plan.md`).
4. Move bounce onto the general `Pose`, remove the `PaddlePose` adapter from `robot/backend.py`, and move
   `PaddlePose` into `bouncer/bounce/` (delete its `KNOWN_DEBT` line).
5. After track B: set `qdd_max`, the lag and `e_n` from the measurements, and redo the lag × restitution grid on the
   Lite 6. The old grid and the stored parameter sets are from the UR arms.
6. **Simulation levels, the ball filter, the bounds.** Spec: `2026-12-18-0215-feat-bounce-sim-levels-plan.md`. Done
   2026-12-18: `bouncer sweep levels` (L0-L4), the ball model with drag as the default (137 -> 147), the bounds in
   `docs/control-and-simulation.md` section 5. Open: an outlier gate, decided on the first 3D takes.

### F. Shared, after the measurements

One cell description that both scenes, the guard and `lite6-check` read. One model builder that attaches a `Tool`,
replacing the two arm models.

## Checks before every commit

`python -m pytest` and `uvx ruff@0.17.7 check bouncer tests`. Touching `bounce/control/`, `bounce/sim/` or
`robot/`: `python -m bouncer sweep dropset --baseline results/20261218-032655-ball-drag-regression` must be
identical, unless the change is meant to alter behaviour, in which case it gets a result folder. Touching
pick-and-place, `robot/` or the shared modules: `python -m bouncer pick-demo --check`. Docs change in the same
commit as the code.

## Never

- Run anything against a real arm IP (`live --backend lite6`, `motion-test --backend lite6`, `lite6-check` without
  `--fake`).
- Call a simulation result true of the real arm.
- Pick between two sources that disagree on a physical value: add a row to `docs/measurements-to-verify.md` and
  ask.
- Add a line to `KNOWN_DEBT` to make a test pass.

## Decisions for the user

- Accept or change `docs/adr/0002-parallel-lanes.md` (proposed).
- Who works each lane.
- Whether `main` requires the CI checks, after U6's first run.
