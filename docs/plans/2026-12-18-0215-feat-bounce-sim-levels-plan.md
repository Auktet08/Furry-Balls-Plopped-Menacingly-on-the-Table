---
title: Simulation levels from perfect ball data, the ball filter, and the bounds - Plan
type: feat
date: 2026-12-18
track: E (bounce), in docs/plans/2026-12-18-0020-feat-lite6-cell-plan.md
---

# Simulation levels, the ball filter and the bounds - Plan

## Goal

Bounce work can start on the day the first 3D ball points arrive (an 800x600 stereo calibration and the
camera-to-base transform). For that:

- the chain from a 3D point to an arm command (filter, mirror law, lateral controller, shaper, guard) is in place
  and tested;
- the simulation says what each layer between perfect ball data and the lab costs, so the first real takes can be
  read against it;
- the bounds the controller works inside (safety and performance) are written down in one place, with the reason
  and the evidence for each.

The user's request (2026-12-18): the state of the arm simulation, taking the ball data as perfect; the simulation's
levels; the bounds chosen for safety and performance; the filters that are necessary, and the mirror law. Rules:
`CLAUDE.md`. Nothing here runs on the real arm.

## Already in place (no work)

| Piece | Where | State |
|---|---|---|
| Mirror law | `bouncer/bounce/control/mirror.py` | In the sim and in `bouncer live` (ghost and Lite 6) since 2026-12-16 |
| Ball filter | `bouncer/bounce/control/predictor.py`, `ballistics.py` | Release detection; a fixed-g least-squares arc of the current flight, refitted on every point; rebound and break detection; the predicted rebound bridges the frames hidden around a contact |
| Command filters | `bounce/control/shaper.py` (Cartesian acceleration and speed limits), `robot/guard.py` (box, tilt, IK, singularity, joint speed and acceleration) | In both backends |
| 3D points in | `bouncer send live` / `send replay` -> UDP -> `bouncer live --backend sim` / `lite6` | Unit tests cover the bounce volume, the link's clock mapping and staleness, and a replay end to end over localhost (`tests/test_sender.py`, `test_ball_link.py`, `test_control_loop.py`). No 800x600 3D take exists yet, and none is on this machine |

The fixed-g arc fit is the filter. With gravity known and no process noise, a Kalman filter on the same ballistic
model converges to this same least-squares estimate. A Kalman filter would differ only by modelling something the
fit leaves out: drag, as process noise, or an innovation gate against outliers. So the question is not whether to
install a filter, but whether either of those is needed. U2 answers it with numbers.

## Units

### U1. The simulation levels: `bouncer sweep levels` and `bouncer sim --level`

Named levels, each a set of `--set` overrides applied to every drop of the standard set after its draw, so every
level runs the same 200 drops (the mount tilt, restitution, drag and the arm's dead-time share stay drawn per drop):

| Level | Ball data | Arm |
|---|---|---|
| L0 | perfect: every frame at 120 Hz, the true centre, no latency, nothing hidden at a contact, no calibration error | ideal: follows the guard's joint targets at once (no lag, no jitter, no clamp of its own); the mirror's assumed lag 0 |
| L1 | perfect | the simulated Lite 6: 40 ms lag, ±2 ms jitter, 20 rad/s² clamp (the defaults) |
| L2 | + camera timing: latency 10-40 ms, ±1 ms stamp jitter, 4% missing frames, alias stretches, 168 ms hidden around each contact | Lite 6 |
| L3 | + 1.1 mm noise and the 5 mm / 0.5° calibration error: **the standard drop set** | Lite 6 |
| L4 | + the measured latency: 55 ms (about 40 ms glass to stamp at 800x600, plus 12-16 ms of pairing wait; CAMERAS.md section 4) | Lite 6 |

- Files: `bouncer/bounce/sim/levels.py` (new: the levels), `sweep.py` (the study), `run.py` (`--level`), tests.
- Test: L3 has no overrides, so its row is the standard drop set; a perfect camera reports the true position of
  every frame, at its exposure time, at once.
- Done when: `sweep levels` writes a result folder with the five rows; the standard drops are unchanged
  (`sweep dropset --baseline results/20261218-020410-paddle-mount-carbon-control`).

### U2. Which filter is necessary (decision from U1's rows)

- **Smoothing (a Kalman filter or longer fits):** necessary if L3 loses clearly more than the set's noise (about 5
  drops) against L2. Noise and calibration error are what smoothing could win back.
- **Drag in the predictor:** with perfect data the fixed-g model is the predictor's only error. Run L1 with the
  ball's drag off; necessary if that passes clearly more than L1.
- **Outlier gate:** today one point more than `break_distance` (5 cm) off the arc ends the flight. The tracker's
  reprojection check and the sender's bounce volume remove most bad points first, and the simulated camera makes
  none, so the sim can't show this. It is decided on the first recorded 3D takes: count the points off their
  flight's arc.

### U3. Build what U2 calls for

Only a filter U2 shows a loss for, as a config switch beside the current behaviour, with a result folder that shows
its effect on the standard drops and on the level that motivated it. If U2 calls for nothing, record that and stop.

### U4. The bounds, in one table

Every limit the bounce controller works inside, what it protects (the arm, the cell, the ball's flight) and where
its value comes from (datasheet, simulation study, guess): `docs/control-and-simulation.md`, a new section.
Physical values stay in `docs/measurements-to-verify.md`.

### U5. Docs and the plan's progress

`docs/control-and-simulation.md` (levels, filter decision, bounds), the README's sweep line (its pass count is
stale since the paddle mount), this plan's progress table, the Lite 6 plan's track E.

## Checks

`python -m pytest`, `uvx ruff@0.17.7 check bouncer tests`, and the standard drops against
`results/20261218-020410-paddle-mount-carbon-control` (identical unless U3 changes a default).

## Progress

All numbers are in simulation, with the JOOLA mount, guard and simulated arm at 20 rad/s².

| Unit | State | Evidence |
|---|---|---|
| U1 | Done 2026-12-18. L0 200, L1 192, L2 145, L3 137 (the standard drops, as the baseline), L4 89 | `results/20261218-030608-levels`; `tests/test_levels.py` |
| U2 | Done 2026-12-18. Drag: needed. Smoothing: not needed (L2 -> L3 costs 8; noise alone, 11). Outlier gate: open until the first 3D takes | `results/20261218-022436-explore-levels`, `-023320-explore-timing-parts`, `-023844-explore-drag-under-timing`, `-024346-explore-effective-g`, `-025057-explore-drag-vs-accel` |
| U3 | Done 2026-12-18: the ball model with drag (`ControlConfig.ball_drag`, default 0.131 /m). Standard drops 137 -> 147; levels L0 200, L1 190, L2 159, L3 147, L4 111. At 0 it gives back the old controller drop for drop | `results/20261218-031550-levels-ball-drag`, `-032340-ball-drag-accel30`, `-032655-ball-drag-regression` (the new baseline), `-033504-ball-drag-joint-accel`; `tests/test_ballistics.py`, `tests/test_r8_real.py` |
| U4 | Done 2026-12-18 | `docs/control-and-simulation.md` section 5 |
| U5 | Done 2026-12-18 | `docs/control-and-simulation.md`, `docs/lab-bringup-lite6.md`, `docs/measurements-to-verify.md` ("Ball drag", camera latency), README, `docs/plans/2026-12-18-0020-feat-lite6-cell-plan.md` |

### What U2 found, against its own rules

- **The drag rule as written was the wrong test.** L1 with the world's drag off passes 195 against 192: within the
  set's noise, so by the rule above drag wasn't needed. The fixed-g model's error is small while the ball is seen,
  but it grows across what the controller has to bridge: the frames hidden around a contact (L1 + the hidden window:
  169 with drag, 189 without) and the camera's latency (L2 145 against 169, L3 137 against 165, L4 89 against 139).
  The decision used those rows.
- **Smoothing, against its rule.** Noise costs more than the rule's 5 drops (L2 -> L3: 8; noise alone at L2: 11),
  but a filter on the same model can't win it back: the fit already is the least-squares estimate over every point
  of the flight, which is what a Kalman filter without process noise converges to. The loss sits where a flight has
  few points: a new flight switches to its own fit at `min_points` (4 points, ~33 ms). Not tried: carrying the
  predicted rebound into the new flight's first points as a prior. Less noise in the points themselves (the 800x600
  calibration, the detector) is the other way to win those drops.
- **An effective g instead of drag** (9.7, 9.5 m/s²) loses 5-9 drops on the standard set and wins 5 at L4: not
  enough.
- **At 30 rad/s²** drag in the model doesn't matter on the standard drops (196 either way), but at L4 it does (163
  -> 179, apex off-band 24 -> 10). So the drag model pays off most where the lab will be: 55 ms of latency.
- **The real ball's drag is unmeasured, and the sources disagree** (`docs/measurements-to-verify.md`, "Ball drag").
  The first check on real data: `bouncer r8-real --pred-drag 0.131` against `--pred-drag 0`.
- **Checks:** with `control.ball_drag=0` the 200 drops match `results/20261218-020410-paddle-mount-carbon-control`
  drop for drop (`sweep dropset --baseline` refuses the comparison because the base config gained a field, so it
  was compared run by run; that result folder was then deleted). pytest and ruff pass.
