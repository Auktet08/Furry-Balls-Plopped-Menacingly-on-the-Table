---
title: Phase 0 before parallel lanes (stereo, pick-and-place, bounce) - Plan
type: refactor
date: 2026-12-17
branch: one short branch per unit off main (`shared/<unit>`), merged before the next starts
execution: code
---

# Phase 0 before parallel lanes - Plan

## Goal

The user will develop stereo vision, pick-and-place and ball bouncing at the same time, in parallel.
`docs/adr/0002-parallel-lanes.md` recommends three lanes, each owning one directory, on one repository and one
`main`, and a short serial phase 0 first. This plan is phase 0: the changes that have to land on `main`, one after
another, before three lanes can work without colliding. When it is done, each lane can open its own worktree and
branch and touch only its own directory, and a shared change has one way in.

## Constraints

- **No behaviour changes.** Every unit is a move, a rule, a test or an addition. Acceptance for any unit that
  touches the control path (`control/`, `robot/guard.py`, `robot/lite6.py`, `sim/`): the 200 standard drops give
  the same result drop by drop as `results/20261216-232817-refactor-regression` (141/200; `runs.json` identical
  apart from wall time). For any unit that touches pick-and-place, `robot/` or the shared modules:
  `python -m bouncer pick-demo --check` ends with the can on its mark and no contacts but gripper-can and can-plate.
- **Command names don't change.** `python -m bouncer live`, `send`, `sim`, `sweep` and the rest keep their names
  and options, so `docs/lab-bringup-lite6.md` and the lab's habits still hold. Only the module paths behind them
  move.
- **Saved configs still load.** A config is saved as JSON keyed by field names, not class locations, so moving a
  dataclass doesn't change any `config.json` in `results/`.
- **Physical values stay unresolved** (`CLAUDE.md` section 1). Nothing here picks +x or +y for the base frame or
  merges the cell descriptions.
- **No branch is open but `main`** (checked 2026-12-17: `main` and the `archive/*` tags only). U3 moves the most
  files; it must land before any lane branch opens. Check again before starting U3.
- **Nothing runs against the real arm or cameras.** Hardware paths are tested with the fake SDK and the synthetic
  stereo rig.

## Findings that drive the work

They are in `docs/adr/0002-parallel-lanes.md` ("What collides if three lanes start on today's code"). These are
the details that decide the order:

1. `bouncer/vision/pipeline.py` imports `BounceEvents`, and `vision/live.py` and `vision/takes.py` build on the ball
   detector and events. So the ball detector and events **can't** leave `vision/` until the pipeline takes its
   detector and listeners from outside (U5). `vision/sender.py` imports nothing that keeps it in `vision/`, so it
   can move now (U3). One function in it is neutral and has another user: `take_points` (a take's accepted
   points), which `tools/fit_transform.py` imports. It moves to a module of its own in `vision/` first (done:
   `vision/track_file.py`; not `takes.py`, which imports OpenCV at module level).
2. `robot/` uses `geometry.PaddlePose` (`backend.py`, `guard.py`). It receives a `scene.Arm` and a `ControlConfig`
   as arguments without importing them; `Lite6Backend` reads `control_cfg.guard` and `control_cfg.face_nominal` to
   build its guard. So `PaddlePose` stays
   shared until U5. The bounce settings can move in U3 because no module outside bounce imports them, except
   `tools/lite6_check.py` (it reads a `RunConfig`), which joins the debt list. (`tools/fit_transform.py` names
   `PhysicsConfig` only in its docstring.)
3. `bouncer/scene.py` imports nothing from `config.py`, but `tools/lite6_check.py` and `tools/fit_transform.py`
   import it, and `robot/` takes its `Arm`. It stays shared until it becomes the one model builder with a `Tool`.
   That is lane work after phase 0.
4. `ball_link.py` is used only by `control/live.py`, `control/realtime.py`, `sim/camera.py` and `vision/sender.py`:
   all bounce after U3. It moves with them.
5. aniposelib is already imported only inside a function (`vision/stereo.py`); MuJoCo and OpenCV are imported at
   module level in many modules, as ordinary dependencies of the `control` and `vision` extras.
6. `spike/` imports no `bouncer.control` or `bouncer.sim` module, so U3 doesn't break it. It does import
   `bouncer.vision.events` and the detector, which stay put.
7. There is no tool that compares a drop set with a baseline; the last regression was compared by hand.

## Work units (in order; each one a commit, or a few, that passes the tests)

- **U1 Decision and plan.** `docs/adr/0002-parallel-lanes.md` and this file. The README's documentation table lists
  both.

- **U2 Rules and the debt ratchet.**
  - `CLAUDE.md` section 2 becomes the one list of import rules; `docs/architecture.md` section 4 links to it and
    keeps the reasons, without a second copy of the list.
  - New and corrected rules: within a task anything may import anything; across tasks nothing. `tools/` imports no
    task (task-specific tools live in their task). The xArm SDK, aniposelib and OpenCascade are imported inside
    functions; MuJoCo and OpenCV are ordinary dependencies of the modules that use them (rule 5 said "heavy
    libraries" but only two were checked). A test for aniposelib like the xArm one.
  - **Debt ratchet** in `tests/test_architecture.py`: rules that today's code doesn't meet yet are checked against an
    explicit list of known violations, each with a pointer to `CLAUDE.md` section 4. A violation not on the list
    fails. An entry that no longer happens also fails, so fixing debt means deleting its line. The first rules
    under the ratchet: `robot/` and `vision/` import no task-specific name from the shared modules
    (`geometry.PaddlePose`, the bounce config classes, `ball_link`), and `tools/` imports no task (today:
    `motion_test`, `r8_real`, `fit_lag`).
  - `CLAUDE.md` section 4 adds the debt not yet listed: the shared modules hold bounce code (`config.py`,
    `geometry.PaddlePose`, `scene.py`, `ball_link.py`); `vision/sender.py` is bounce code; `tools/fit_transform.py`
    calibrates with the paddle as target; the stereo calibration scripts are not versioned (`calib/` is ignored).
  - Rename `test_vision_shares_only_the_link_config_and_geometry_with_the_control_side` to what it checks.
  - Check: `pytest`, `ruff`; a deliberately added violation in a scratch module fails the ratchet, and so does a
    removed one left on the list.

- **U3 Bounce gets one directory.** All `git mv`, history kept:
  - `take_points` moves from `vision/sender.py` to `vision/track_file.py` (the sender, `fit_transform` and the tests
    import it from there), so the sender's move takes nothing neutral with it. Not into `takes.py`: it and
    `stereo.py` import OpenCV, and `send replay` and `fit-transform` run without it.
  - `bouncer/control/` → `bouncer/bounce/control/`; `bouncer/sim/` → `bouncer/bounce/sim/`;
    `bouncer/vision/sender.py` → `bouncer/bounce/sender.py`; `bouncer/ball_link.py` → `bouncer/bounce/ball_link.py`.
  - `tools/motion_test.py`, `r8_real.py`, `fit_lag.py` → `bouncer/bounce/tools/`.
  - The bounce settings move from `bouncer/config.py` to `bouncer/bounce/config.py`: `LoopConfig`, `PredictorConfig`,
    `MirrorConfig`, `LateralConfig`, `ShaperConfig`, `ControlConfig`, `PhysicsConfig`, `ArmResponseConfig`,
    `CameraConfig`, `DropConfig`, `RunConfig`, and `add_config_args` / `config_from_args` (they build a
    `RunConfig`). The shared `config.py` keeps the machinery (`check_choice`, `save_config`, `load_config`,
    `apply_overrides`), `G`, and the arm's settings (`GuardConfig`, `Lite6Config`).
  - The rules follow the new paths: the controller's purity rule applies to `bouncer/bounce/control/` except
    `live.py`; the bounce task is the prefix `bouncer.bounce`; `ball_link` leaves the shared list. The ratchet loses
    the three tool entries and `vision.sender`'s, and gains `tools.lite6_check` → `bouncer.bounce` (its
    `RunConfig`). Inside bounce, a new test keeps the two processes apart (the sender imports no `control/`, `sim/`
    or `robot/`; `control/` imports no `vision/` or sender).
  - First, in its own commit: `sweep dropset --baseline <result folder>` compares the new `runs.json` with the
    baseline's drop by drop, ignoring wall-time fields, and exits non-zero on any difference. U3's check and U6's CI
    job both use it.
  - `COMMANDS` in `bouncer/__main__.py` points at the new modules; the 11 test files that import `control` or
    `sim` get the new paths (tests stay in one flat folder: one file per module, so lanes rarely collide);
    `docs/architecture.md` sections 4 and 11 (new rows: old path → new), `docs/control-and-simulation.md` (8
    lines), `CLAUDE.md` sections 2 and 3 ("a setting" goes in its task's `config.py`, or the shared one only if
    the arm or cameras need it) and the README's layout lines.
  - Check: `pytest` (every command's `--help` through `tests/test_cli.py`), `ruff`,
    `sweep dropset --baseline results/20261216-232817-refactor-regression` identical, `pick-demo --check`
    unchanged, and a `config.json` from an older result folder loads with `--config`.

- **U4 Worktrees share data.** (Touches only `bouncer/paths.py` and docs; it can be done alongside U3.)
  - `BOUNCER_DATA`: when set, `CALIB`, `RUNS` and `CELL_MESHES` (and `models/`, once something reads it) live under
    it, so every worktree sees one copy of the calibrations, takes and generated meshes. `BOUNCER_MENAGERIE`: when
    set, the menagerie is read from there instead of the checkout's submodule. Unset, everything is where it is
    today. `RESULTS` and `CONFIG` stay in the checkout: they are in git, and a lane commits its result folders on
    its own branch.
  - The Windows interpreter run from WSL (how the cameras are reached) sees a WSL variable only if `WSLENV` lists
    it; `/p` translates the path: `WSLENV=BOUNCER_DATA/p:BOUNCER_MENAGERIE/p`.
  - Documented in `CLAUDE.md`: creating a lane worktree (`git worktree add ../<repo>-<lane> -b <lane>/<topic>
    main`), the two variables, and running commands as `python -m bouncer` from the worktree's root (the
    `bouncer` console script from `pip install -e .` runs the checkout it was installed from).
  - Check: unit tests for both variables, set and unset; from a second worktree, `python -m bouncer` imports that
    worktree's code (print `bouncer.__file__`) and finds the shared calibrations; the same through the Windows venv
    with `WSLENV` set.

- **U5 The two shared interfaces, added beside the old ones.** Signatures, docstrings and contract tests; the old
  call paths keep working, so nothing in bounce has to change yet.
  - `robot/`: a general `Pose` (position and rotation) in `bouncer/geometry.py`; a `Tool` (name, TCP offset in the
    flange frame, payload mass and centre of mass) in `bouncer/robot/tool.py`; guard limits supplied by the task (a
    workspace region and an orientation limit) instead of being built from the bounce point and a tilt from +z,
    with the current behaviour as the bounce task's limits; `ArmBackend` gains a method that takes a `Pose`, and
    the `PaddlePose` method becomes an adapter onto it; `Lite6Backend` takes a `GuardConfig`, the task's guard limits
    and a `Tool` instead of the whole `ControlConfig`. One contract test suite runs against both the simulated backend
    and `Lite6Backend` on the fake SDK. Point-to-point moves and the gripper are not added here: the pick-and-place
    lane adds them against this protocol, as shared PRs, with the fake SDK extended to match.
  - `vision/`: a `Detector` protocol that `BallDetector` meets; `TrackingPipeline` takes its detector and its event
    listeners from the caller instead of building `BounceEvents` itself (the bounce task passes them); a call on
    `Stereo` that locates a static object from many frames of detections, with no time sync, and reports its
    reprojection error. Contract tests on the synthetic stereo rig (`tests/stereo_rig.py`).
  - The robot half and the vision half touch different files and can be done in either order or side by side.
  - Check: `pytest` (the tracker golden test unchanged), `ruff`, the 200 drops identical (the guard and the Lite 6
    backend are on the control path), `pick-demo --check` unchanged.

- **U6 CI checks by path.** In `.github/workflows/ci.yml`, one workflow, so that a skipped check still reports:
  GitHub leaves a required check from a workflow skipped by a `paths:` filter pending, which blocks the merge.
  - A first job lists the changed files (`git diff --name-only` against the base; no third-party action). The
    existing ruff and pytest job runs always. A `pick-demo --check` job runs when `bouncer/pickplace/`,
    `bouncer/robot/`, `bouncer/*.py`, `workspace_bounds/` or the menagerie pin change. A drop-set job runs
    `sweep dropset --baseline` when `bouncer/bounce/`, `bouncer/robot/` or `bouncer/*.py` change.
  - Before the drop-set job is made required: run it once in CI and compare with the local baseline. Nobody has
    checked that every drop comes out identical on another machine. If they differ, CI gets its own baseline
    folder made in CI, and the local check keeps the local one. A GitHub-hosted runner has 2-4 cores against the
    16 the baseline used, so expect several minutes; set the timeout to match.
  - Check: on a branch, a docs-only change skips both extra jobs and is still mergeable; a change in `robot/` runs
    both.
  - Requiring these checks on `main` is a GitHub setting: the user's decision. Pushing needs the user's go-ahead.

- **U7 Lane rules.**
  - The root `CLAUDE.md` gains a "Parallel work" section: the lanes and what each owns, branch names
    (`stereo/`, `pickplace/`, `bounce/`, `shared/`), the shared-PR rule (add the new API, move callers, remove the
    old; all three checks; at most one open per layer), worktrees (from U4), hardware booked one lane at a time,
    calibrations never overwritten.
  - One `CLAUDE.md` per lane directory (`bouncer/bounce/`, `bouncer/pickplace/`, `bouncer/vision/`): the lane's
    scope, its acceptance check, what it must not touch, and its open debt. Claude Code reads a directory's
    `CLAUDE.md` when it works on files there, so each parallel session gets its lane's rules.
  - The files every lane adds rows to, grouped by lane so lanes add in different places: `COMMANDS` in
    `bouncer/__main__.py` and the README's command table. (`docs/measurements-to-verify.md` is already grouped by
    area.) `docs/architecture.md` gets a short section per lane and links to the ADR.
  - Check: `pytest` (`tests/test_cli.py` still finds every command in the README), `ruff`.

## Progress

| Unit | Commit | Status |
|---|---|---|
| U1 Decision and plan | e072b13 | Done (2026-12-17); the ADR is still "proposed". |
| U2 Rules and the debt ratchet | 75d0a8b | Done (2026-12-17). `KNOWN_DEBT` holds 4 tool entries and 5 for the neutral layers. A probe module that imports `bouncer.sim` from `tools/` failed the ratchet, and so did a listed entry that never happens; both were checked by hand, and `ratchet()` has its own unit test. 315 tests pass, ruff clean. No code outside the tests changed, so the 200 drops and `pick-demo --check` were not run. |
| U3 Bounce gets one directory | 4118240, 992aeea, 88d436f | Done (2026-12-17). `sweep dropset --baseline` first; `take_points` into `vision/track_file.py`; then the move and the config split in one commit (rule 5 would otherwise read as met for one commit and unmet in the next). 200 drops: 141/200, identical drop by drop to `results/20261216-232817-refactor-regression` (`results/20261217-182820-u3-bounce-directory-regression`). `pick-demo --check`: 0.8 mm from the mark, no stray contacts. Saved configs: the same 20 of 121 load before and after (101 predate the current fields and failed before too). Importing the sender and `fit_transform` still loads no OpenCV. 324 tests pass, ruff clean. `KNOWN_DEBT`: 1 tool entry (`lite6_check`), 2 for the neutral layers (`PaddlePose` in `robot/`). Command names unchanged. |
| U4 Worktrees share data | af66ac0, f8a594b, b68d928 | Done (2026-12-17). `BOUNCER_DATA` is laid out like a checkout (`calib/`, `runs/`, `workspace_bounds/meshes/cell/`), so it can be the main checkout; `BOUNCER_MENAGERIE` points at one Menagerie. Three paths that bypassed `paths.py` now use it (`r8-real`'s runs, `fit-transform --out`, a take report's session). Checked by hand in a throwaway worktree: `python -m` imports the worktree's code, `latest_session()` finds a session in the shared folder, `pick-demo --check` passes with `BOUNCER_MENAGERIE` and fails without it (no submodule in a new worktree). The Windows `.venv` python run from WSL sees the variables only with `WSLENV=BOUNCER_DATA/p:BOUNCER_MENAGERIE/p`, and then reads the translated paths. 330 tests pass, ruff clean. No behaviour change with the variables unset. |
| U5 The two shared interfaces | 7973270 | Done (2026-12-17). Robot: `geometry.Pose`; `Tool` in `robot/tool.py`; `GuardLimits` supplied by the task (bounce's built in `bounce/paddle.py` from `GuardConfig`'s box fields and `face_nominal`, as before); `ArmBackend.send_tcp_pose`, with `send_pose_guarded` as the adapter: a `PaddlePose` has the five members the guard reads, so it goes through as it is (converting it to a `Pose` would round differently and could move the drops); `Lite6Backend(arm_cfg, arm, tool, guard_cfg, limits, q_start)`. One contract suite on both backends (`tests/test_arm_backend_contract.py`). Vision: `Detector`, which `BallDetector` meets; `TrackingPipeline(events=...)` takes its event finder from the caller and no longer imports `BounceEvents`. The detector comes in through `LiveTracker(detector_factory=...)`, not the pipeline as planned, because the pipeline never built one (the cameras run it). `track` passes the ball detector and `BounceEvents`. `Stereo.locate_static`: each camera's median point, triangulated, with reprojection and spread. Contract tests on the synthetic rig (`tests/test_vision_contracts.py`); the tracker golden test unchanged. 200 drops: 141/200, identical drop by drop to the U3 regression (`results/20261217-185607-u5-interfaces-regression`). The box and tilt clamps acted in no drop, so for those branches the evidence is the guard tests. `pick-demo --check`: 0.8 mm from the mark, no stray contacts. 367 tests pass, ruff clean. `KNOWN_DEBT`: the `robot.guard` line for `PaddlePose` is gone; `robot.backend` keeps it (the adapter). Left as debt (`CLAUDE.md` section 4): the box fields and the payload in the shared configs, the ball detector and events in `vision/`. |
| U6 CI checks by path | 1965ed8, 5ad4698, 63c1a2c | Implemented (2026-12-18); pushed the same day. First CI run (50245168591, the U6 commit): `changes` picked every job (the workflow changed), ruff and pytest passed; `pick-demo` failed on MuJoCo 4.2.0 (the job isn't pinned: the can ends 8.4 mm off, against 0.8 mm on 4.1.0, the same on the lab machine with 4.2.0; the user left it failing); `dropset`, pinned to the baseline's versions, passed 141/200 like the baseline but every drop differs, from the first bounce at about 4e-14 relative, growing about tenfold a bounce, with 4 drops flipping pass and fail. The lab CPU has no AVX-512 (NumPy reports X86_V3), which suggests different SIMD paths; not confirmed. So the drop set can't be compared with a lab baseline in CI: the plan's fallback (a baseline made in CI) or forcing NumPy's X86_V3 path is the user's decision. A docs-only change skipping both jobs on GitHub, and still mergeable, isn't shown yet. First, `pick-demo --check` got an exit status (1 unless the can ends within 5 mm of its mark, 2 mm of standing on the plate and 2 deg of upright, with no other contact): it always exited 0, so a CI job could never fail. Then `.github/workflows/ci.yml`: a `changes` job lists the changed files with `git diff` (pull request: the merge commit against its first parent; push: against `before`, a new branch against the default branch; by hand or with no base: every job) and `.github/changed_jobs.py` picks the jobs; `pick-demo` and `dropset` run when it says so, and also when `changes` itself failed; ruff and pytest run always. Two deviations from the spec: both jobs also watch `workspace_bounds/` and the menagerie pin (the bounce scene reads `bounds.yaml` and the Lite 6 model), and a change to `.github/` or `pyproject.toml` runs both. The drop-set job pins MuJoCo 4.1.0 and NumPy 2.5.5 (the versions that made the baseline) and uploads its result folder. `tests/test_ci_paths.py` follows the imports (inside functions too) from each job's command and checks that every module and every repository file read through `paths` matches the job's patterns; taking `bouncer/robot/` or `workspace_bounds/` out of the drop-set patterns fails it. Checked locally: actionlint clean; the `changes` step run in a scratch clone gives no jobs for b68d928 (docs only), both for 7973270 (U5, `robot/`), `pickplace` only for 1965ed8, both for an unfetchable `before`, and the same for a pull request's merge commit. Not yet checked: the jobs on GitHub, mergeability with a skipped job, and whether the 200 drops come out identical on a hosted runner (if not, CI gets a baseline made in CI from the uploaded folder). 391 tests pass, ruff clean. Experiment 1 (d8d1214, run 50250667814; `BASELINE` moved to the paddle-mount folder, which `main` reproduces on the lab machine): NumPy held to X86_V3 on an Intel Xeon Platinum 8573C with AVX-512, and still every drop differs (133/200 against 137, the first bounce about 4e-14 off, 8 drops flip), so NumPy's SIMD routines weren't the cause, or not the only one. The runner runs Ubuntu 26.04 like the lab machine (glibc 2.43 here). Experiment 2: the OpenBLAS NumPy bundles picks Haswell routines on the lab machine and AVX-512 ones on such a Xeon; `OPENBLAS_CORETYPE=Haswell` holds it to the lab's. Result (fe78b05, run 50251851783, same Xeon, NumPy at X86_V3 and OpenBLAS at Haswell): 137/200 like the lab, 181 drops identical, the other 19 differing only in `envelope.min_margin.inner_m`, in the last digit. That margin came from `np.hypot`; `bouncer/scene.py` now uses `math.hypot`, which gives the lab machine the same 200 drops to the last digit (rerun 2026-12-18). Run 50253609788 (1817b79): identical to the lab, drop by drop, 137/200, so the drop-set job passed for the first time. That runner was an AMD EPYC 7763 (no AVX-512, the same Zen 3 family as the lab's Ryzen 7 5800H), so an Intel Xeon runner matching after the `math.hypot` change is expected but not yet seen; the machine step logs which CPU each run gets. `pick-demo` still fails on MuJoCo 4.2.0, left as is. Run 50255093096 (e2d8b6b, a lane `CLAUDE.md` under `bouncer/bounce/` and plans): an AMD EPYC 9V45 with AVX-512, NumPy at X86_V3 and OpenBLAS at Haswell, identical to the lab drop by drop, so the switches hold on an AVX-512 CPU; `pick-demo` was skipped, as its paths didn't change, and the run as a whole passed. |
| U7 Lane rules | (this commit) | Done (2026-12-18). Root `CLAUDE.md` section 7 "Parallel work": the lanes and what each owns (stereo also looks after the camera commands in `tools/`), branch prefixes, merging through `main`, the shared-branch rule (add, move callers, remove; all three checks; one open per layer), the files every lane adds to, hardware booked one lane at a time, calibrations never overwritten. A `CLAUDE.md` in `bouncer/bounce/`, `bouncer/pickplace/` and `bouncer/vision/`: scope, check, what not to touch, open debt. `COMMANDS` and the README's command table are grouped by lane in the same order (bounce by process inside its group), and a new test in `tests/test_cli.py` keeps the two orders equal; `--help` lists the commands in the new order, nothing else changed. `docs/architecture.md` section 12, one part per lane, links the ADR. While writing the bounce lane's file: `main` holds the paddle-mount change (518a760, 137/200), which didn't move CI's `BASELINE`; rerun here, `main` reproduces `results/20261218-020410-paddle-mount-carbon-control` drop by drop. `BASELINE` is left as is until the CI baseline question above is settled. Full pytest and ruff pass. |

## Order, and what can overlap

U1 → U2 → U3 → U5 → U6 → U7, with U4 alongside U3. U2 comes first, so the ratchet watches the move itself shrink
the debt. U3 comes before any lane branch exists. U5 comes after U3 because the bounce adapters live in
`bouncer/bounce/`. U6 needs U3's paths and its `--baseline`. U7 documents the final layout.

When the lanes can start:

- **Pick-and-place**, simulation work inside `bouncer/pickplace/` only: any time. Phase 0 doesn't touch that
  directory. Using `robot/` waits for U5.
- **Bounce:** after U3 (its whole directory moves).
- **Stereo:** after U5's vision half (it rewrites the pipeline's construction).

**Hardware work doesn't wait for phase 0.** Camera calibration writes a new `calib/<session>/` folder. U4 only
lets worktrees find that folder; it doesn't move or change it.

## Each lane's first items after phase 0

- **Stereo:** bring the calibration procedure (`record_calib.py`, `run_calib.py`, `desk_frame.py`, kept today in
  the ignored `calib/` folder) into the package as commands, so they are versioned; implement the static-object
  call for pick-and-place; a camera-to-base procedure that doesn't need the paddle (`fit_transform`); then, as a
  shared PR, move the ball detector and events into `bouncer/bounce/`. Open question carried over from
  `docs/architecture.md` section 3: whether the stamp-alias candidate earns its frame of pairing wait.
- **Pick-and-place:** point-to-point moves and the gripper in `robot/` (shared PRs, fake SDK included); replace the
  `Kinematics` in `pickplace/demo.py` with `robot/`; take the can's position from the stereo static call.
- **Bounce:** move to the general `Pose` and remove the `PaddlePose` adapter from `robot/` (then `PaddlePose` moves
  into `bouncer/bounce/`); the stale simulator camera latency (25 ms default against ~40 ms measured plus pairing)
  is a behaviour change, so it needs a result folder.
- **Shared, after the user's measurements:** one cell description read by both scenes, the guard and
  `lite6-check`; one model builder that attaches a `Tool` (replacing the two arm models).

## For the user

- Accept or change `docs/adr/0002-parallel-lanes.md` (status: proposed).
- Who works which lane: people, Claude sessions, or both.
- Whether `main` requires CI checks (a GitHub setting), after U6's first run.
- The base frame's direction and the cell's dimensions (`docs/measurements-to-verify.md`): on the critical path of
  both arm lanes.

## Out of scope

- Separate packages or repositories (the ADR says when to revisit).
- Any change to the control law, its defaults or the simulator's physics.
- Splitting `tests/` into a folder per lane.
- CODEOWNERS, until more than one person reviews.
- Reformatting.
