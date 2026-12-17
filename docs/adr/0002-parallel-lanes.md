# ADR 0002: Three lanes in parallel on one repository and one `main`

- **Status:** proposed (2026-12-17). The user decides.
- **Context:** stereo vision, pick-and-place and ball bouncing will be developed at the same time, by people and by
  Claude sessions working in parallel. All three stand on the same shared layers (`robot/`, `vision/`, the shared
  modules), which still carry the bounce task's assumptions (`CLAUDE.md` section 4).
- **Decision (recommended):** keep one repository, one package and one `main`. Split the work into three **lanes**.
  Each lane owns one directory and works in its own git worktree on short branches that merge back within days.
  Changes to the shared layers go in their own small PRs, one at a time per layer. Before the lanes start, a short
  serial **phase 0** on `main` removes what would make them collide
  (`docs/plans/2026-12-17-1200-refactor-parallel-lanes-phase0-plan.md`).

## The lanes

| Lane | Owns | Its acceptance check |
|---|---|---|
| Stereo | `bouncer/vision/`: cameras, calibration, triangulation, camera-to-base | `pytest` (tracker golden test, synthetic stereo rig) |
| Pick-and-place | `bouncer/pickplace/` | `python -m bouncer pick-demo --check` |
| Bounce | `bouncer/bounce/` (today `control/` + `sim/` and the bounce parts kept elsewhere) | the 200 standard drops, unchanged drop by drop |
| No lane | `bouncer/robot/`, the shared modules, `tests/test_architecture.py`, `bouncer/__main__.py` | all three |

The stereo lane is different from the other two: it owns a task-neutral layer, so its rule is the opposite of a
task's. Nothing ball- or can-specific goes into it; both tasks plug their detectors and listeners into it.

`robot/` has no lane. Pick-and-place needs it changed (a tool, point-to-point moves, the gripper) and bounce depends
on it staying as it is, so every change to it is a shared PR that passes both tasks' checks.

## Why this setup and not the alternatives

1. **Separate repositories per lane: no.** Both tasks are still reshaping `robot/` and `vision/`. Across
   repositories each such change becomes a release plus a version bump in two other repositories, and the single
   commit that moves code down a layer and updates both callers (`CLAUDE.md` section 3) is no longer possible.
2. **Several installable packages in one repository (a uv workspace: core, vision, bounce, pick-and-place): not
   yet.** It would give hard boundaries and per-package dependencies. But `tests/test_architecture.py` already
   enforces the boundaries at no cost, and the extras in `pyproject.toml` (`control`, `vision`, `cad`) already split
   each process's dependencies. Revisit once the `robot/` and `vision/` interfaces stop changing, or when a lane
   needs its own release cadence.
3. **A long-lived branch per lane: no.** The `archive/*` tags are what that left behind last time
   (`refactor/arch-combined`, the two-branch compare). Each lane branch would carry its own edits to the shared
   layers, and the hardest merge would come at the end. Short branches show conflicts while they are small.
4. **Lanes as directories rather than as people's habits.** One directory per lane makes every other mechanism
   one line: the architecture test's prefix, the CI path filter, a `CLAUDE.md` per lane, and (if more people review)
   a CODEOWNERS entry.

## What collides if three lanes start on today's code

From reading the code on 2026-12-17:

1. **Bounce has no single home.** Besides `control/` and `sim/`, bounce code sits in places meant to be shared or
   neutral: `config.py` is the bounce config (`ControlConfig`, `RunConfig`, physics, drops, the simulated camera);
   `geometry.PaddlePose`, `scene.py` (paddle and ball) and `ball_link.py` are bounce-only. In `vision/`,
   `sender.py` imports `ControlConfig` and `RunConfig`, and the pipeline builds bounce events itself
   (`pipeline.py` imports `BounceEvents`; `live.py` builds the `BallDetector`). The rule "a setting goes in
   `bouncer/config.py`" would also send pick-and-place settings into the bounce config. Three tools import the
   bounce task (`motion_test`, `r8_real`, `fit_lag`), and `fit_transform` calibrates camera-to-base with the paddle
   face as its target, which a gripper doesn't have.
2. **Pick-and-place can't use `robot/` or `vision/` yet.** `ArmBackend.send_pose_guarded` takes a `PaddlePose`,
   `PoseGuard` clamps to a box around the bounce point and a tilt from +z, `Lite6Backend` takes the bounce
   `ControlConfig` (it reads its `guard` and `face_nominal` to build the guard), and the tracker only knows a moving ball. So pick-and-place waits,
   edits these while bounce depends on them, or duplicates them: `pickplace/demo.py` already has its own
   `Kinematics`.
3. **A new worktree has no data.** `bouncer/paths.py` puts `calib/`, `runs/`, the cell meshes and the menagerie
   submodule inside the checkout. A second worktree has no calibrations or takes, and needs its own 2 GB submodule.
   The `bouncer` console script from `pip install -e .` always runs the code of the checkout it was installed from;
   `python -m bouncer` from a worktree's root runs that worktree's code.
4. **The bounce regression is by hand.** The 200 drops are the only check that catches a shared change breaking
   bounce, and they aren't in CI (`.github/workflows/ci.yml`). `pick-demo --check` isn't in CI either.
5. **The rules have gaps** (found in a review on 2026-12-17): no rule says what `tools/` or `sim/` may import, the
   "heavy imports inside functions" rule is enforced only for the xArm SDK and OpenCascade, and the rules are written
   twice (`CLAUDE.md` section 2, `docs/architecture.md` section 4) and already differ.
6. **The stereo calibration procedure isn't versioned.** Its scripts (`record_calib.py`, `run_calib.py`,
   `desk_frame.py`, `docs/plans/anipose-setup.md`) live in `calib/`, which git ignores. This checkout doesn't have
   them at all.

## Phase 0

Serial on `main`, in this order; the plan has the steps and their checks:

1. Close the rule gaps, and add a **debt ratchet** to the architecture test: every known violation is listed, a new
   one fails the test, and a fixed one has to come off the list. "Move toward the layers, never away" then holds
   even when nobody sees all three lanes' diffs.
2. **Give bounce one directory**, `bouncer/bounce/`: `control/`, `sim/`, the vision sender, `ball_link.py`, the
   bounce settings and the bounce-only tools. This changes no behaviour. It happens before any lane branch opens,
   because a move later conflicts with every open branch. Whatever `robot/`, `vision/` or the neutral tools still
   use (`PaddlePose`, `scene.py`, the ball detector and events) stays where it is until the interfaces in step 4
   let it move.
3. **Let worktrees share data:** environment overrides in `bouncer/paths.py` for the local data and the menagerie.
4. **Define the two shared interfaces, adding before removing.** `robot/`: a `Tool`, a general pose, a guard set up
   per task. `vision/`: a detector and listeners passed into the pipeline, and a static point triangulated for
   pick-and-place. Signatures and contract tests first; the lanes write the implementations.
5. **CI checks by path:** `pick-demo --check` when pick-and-place, `robot/` or the shared modules change; the 200
   drops when bounce, `robot/` or the shared modules change.
6. **Lane rules:** a `CLAUDE.md` per lane directory, the parallel-work rules in the root `CLAUDE.md`, and the
   files every lane adds rows to grouped by lane.

## Rules once the lanes run

- **Branches** are named `stereo/…`, `pickplace/…`, `bounce/…` or `shared/…`, each worked in its own worktree,
  rebased on `main` and merged within days. `main` always passes CI.
- **Shared PRs.** A change to `robot/`, the shared modules, the architecture test or another lane's directory is its
  own `shared/` branch: add the new API, move the callers, then remove the old one. It passes all three checks and is
  merged before the lane uses it. At most one shared PR per layer is open at a time, so two lanes never write the
  same files.
- **Hardware is the real bottleneck:** one arm, one cell, two cameras. Lanes work in simulation and against the
  fake SDK, the synthetic stereo rig and recorded takes. Hardware time is booked one lane at a time. Moving a camera
  breaks every lane's calibration, so each calibration is a new `calib/<session>/` folder and is never overwritten.
  Runs on the real arm stay with the user (`CLAUDE.md` section 1).
- **Physical values stay unresolved in code** (`CLAUDE.md` section 1). The base frame's direction (+x or +y into the
  case) and the cell's dimensions are on the critical path of both arm lanes; only the user's measurement clears
  them, and then the cell gets one description that both tasks and the guard read.

## When to revisit

- The `robot/` and `vision/` interfaces have gone several weeks without a breaking change: consider separate
  packages (point 2 above).
- More than one person reviews: add a CODEOWNERS file, one entry per lane directory, with `robot/` and the shared
  modules needing approval from both task lanes.
- A lane needs its own release cadence or its own dependency set that the extras can't express.
