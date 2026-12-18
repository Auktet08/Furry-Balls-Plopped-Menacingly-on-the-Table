# CLAUDE.md: how to work in this repository

One UFACTORY Lite 6 arm, one cell, two stereo cameras, and two tasks built on the same foundations: **stereo
pick-and-place first, then ping-pong bouncing**. Both rest on 3D stereo triangulation and arm motion, so those live
in shared, task-neutral layers, and each task sits on top of them. These rules keep it that way. People: the same
rules apply to you; `docs/architecture.md` explains the design behind them.

## 1. Nothing about the real arm or cell is verified

- No check has been run on the real Lite 6. Every frame, dimension, offset, mass and placement comes from CAD, a
  datasheet or a guess until the user measures it. The list, with where each value lives, is
  `docs/measurements-to-verify.md`.
- Known conflict: `bouncer/pickplace/scene.py` puts the base's +x into the case, while `workspace_bounds/bounds.yaml`,
  the bounce code and `lite6-check` assume +y. Don't resolve it in code; the measurement decides.
- Don't describe a simulation result as true of the real arm. Say "in simulation".
- When two sources disagree on a physical value, don't pick one: add or update the row in
  `docs/measurements-to-verify.md` and ask the user.
- Any new physical value (a size, a pose, a mass, an offset) gets a row in that file with its source.
- Never run anything against a real arm IP (`live --backend lite6`, `motion-test --backend lite6`, `lite6-check`
  without `--fake`) on your own. The user runs those, at the arm, with a hand on the e-stop.

## 2. The layers

```
            bouncer/__main__.py            the command table: the only module that names every command
   ┌──────────────── tasks ─────────────────┐
   bounce/                  pickplace/              tools/   lab and analysis commands for any task
   (control/, sim/, ...)    (pick-and-place)                 (use robot/, vision/, shared; no task)
   └───────────────────┬────────────────────┘
          robot/                 vision/          task-neutral hardware layers: the arm, the cameras
   shared modules: paths, config, geometry, scene, results
```

What may import what. This is the one list of the rules; `docs/architecture.md` section 4 gives the reasons, and
`tests/test_architecture.py` enforces them. A new boundary gets a test there in the same commit.

1. The shared modules import no subpackage.
2. `robot/` and `vision/` import only the shared modules: never a task or `tools/`. They use nothing the shared
   modules still hold for one task only (today `PaddlePose`).
3. **A task is one directory, and the two tasks never import each other.** Bounce is `bounce/` (the controller in
   `control/`, its simulator in `sim/`, the vision side's `sender.py`, `ball_link.py` between the two processes, its
   lab commands in `tools/`); pick-and-place is `pickplace/`. Inside a task, modules may import each other and the
   layers below (`sim/` uses `control/` and `robot/`), within rule 4. Nothing outside a task imports it.
   Inside bounce, the two processes stay apart: `sender.py` imports no `control/`, `sim/` or `robot/`, and `control/`
   imports no `vision/` or `sender.py`.
4. `bounce/control/` (except `live.py`, its command) is pure: no `robot/`, `vision/`, `sim/`, `tools/`, sockets, OpenCV,
   MuJoCo, the xArm SDK, aniposelib or OpenCascade.
5. `tools/` holds lab and analysis commands that any task can use. A tool imports `robot/`, `vision/` and the
   shared modules, never a task: a command for one task lives in that task. Nothing outside `tools/` imports it (the
   command table names its modules as strings).
6. Three libraries are imported only inside functions, in the modules that need them, so `--help`, the simulator
   and the tests run without them: the xArm SDK (`robot/lite6.py` and `tools/`), aniposelib (`vision/`) and
   OpenCascade, `OCP` (`tools/cell_meshes.py`). MuJoCo and OpenCV are ordinary dependencies of the modules that use
   them (the `control` and `vision` extras) and may be imported at module level.
7. Nothing in `bouncer/` imports `tests/` or `spike/`, touches `sys.path` or loads a module by file path.
8. File locations come from `bouncer/paths.py`, never from `Path(__file__)` arithmetic.

Rules 2 and 5 aren't met yet. Their known violations are listed in `KNOWN_DEBT` in `tests/test_architecture.py` (the
debt ratchet): a violation that isn't listed fails the tests, and so does a listed one that no longer happens. When
you fix debt, delete its line. Never add a line to make a test pass; move the code toward the layers instead
(section 4).

## 3. Where new code goes

| The code is... | It goes in |
|---|---|
| Used by one task only, a lab command for one task included | That task: `bounce/` (`control/` only if pure, rule 4; lab commands in `bounce/tools/`), `pickplace/` |
| A lab or analysis command any task can use | `tools/` (rule 5) |
| Needed by both tasks: cameras, calibration, triangulation, camera-to-base transforms, kinematics, the arm driver, the safety guard, cell geometry | `robot/`, `vision/` or a shared module, written for any task: no `PaddlePose`, ball, can or bounce-config assumptions in it |
| Already in a task and now needed by the other | Move it down a layer first, in its own commit, then use it from both. Never import across tasks |
| A command | A module with `main(argv=None)` and `argparse.ArgumentParser(prog="bouncer <command>")`, registered in `COMMANDS` in `bouncer/__main__.py` and listed in the README's Commands table, both in its lane's group (`tests/test_cli.py` checks all three) |
| An experiment or one-off demo | `spike/` (it may import the package; nothing imports it) |
| A setting | A dataclass field with its unit in the name or comment; JSON configs refuse unknown keys. In its task's `config.py` (`bouncer/bounce/config.py`; pick-and-place: in `pickplace/`), or in `bouncer/config.py` only if the arm or cameras need it whatever the task |
| Cell data | `workspace_bounds/` (`bounds.yaml`, the CAD); generated meshes in `workspace_bounds/meshes/` (not in git) |
| Evidence for a default | A result folder in `results/` (`bouncer.results.new_result_dir`) |
| Calibrations, takes, model weights, vendor manuals | Kept local (`calib/`, `runs/`, `models/`, `docs/manuals/`), or under `$BOUNCER_DATA` to share them between worktrees (section 6); never committed |

## 4. Known debt: move it toward the layers, never away

These predate the rules. When you touch one, move it a step toward its target in its own commit, and don't add to it.
The import-level part is listed in `KNOWN_DEBT` (section 2). The plan that clears most of it is
`docs/plans/2026-12-17-1200-refactor-parallel-lanes-phase0-plan.md`.

- **The shared modules still hold bounce code.** `geometry.PaddlePose` and `scene.py` (paddle and ball) are
  bounce-only; `GuardConfig`'s box fields (`box_*`, `tilt_max_deg`) and `Lite6Config`'s payload are the paddle's
  (`bounce/paddle.py` turns them into `GuardLimits` and a `Tool`). `robot/` takes a general `Pose`, a `Tool` and
  `GuardLimits` since U5, so nothing blocks the move. Target: `PaddlePose` and those fields into the bounce task
  (moving config fields changes the saved-config format: plan the migration).
- **Two tools still assume the paddle.** `tools/lite6_check.py` reads bounce's `RunConfig` (the paddle model, its
  start pose, the guard); `tools/fit_transform.py` calibrates camera-to-base with the paddle face as its target.
  Target: checks and a calibration procedure that work with either tool.
- **The stereo calibration procedure isn't versioned.** Its scripts (`record_calib.py`, `run_calib.py`,
  `desk_frame.py`) live in `calib/`, which git ignores. Target: commands in the package.

- **`robot/` still carries the paddle adapter.** `ArmBackend.send_pose_guarded` (a `PaddlePose`) remains beside
  `send_tcp_pose` (a `Pose`) for the bounce loop, so `robot/backend.py` still imports `PaddlePose` (`KNOWN_DEBT`).
  The driver has no Mode 0 point-to-point moves or gripper, and pick-and-place doesn't use `robot/` yet: it has its
  own `Kinematics` in `pickplace/demo.py`. Target: the adapter moves into bounce; the pick-and-place lane adds
  point-to-point moves and the gripper against the `ArmBackend` contract (shared PRs, the fake SDK extended).
- **Two arm models.** `bouncer/scene.py` (Lite 6 + paddle, `Arm`) and `pickplace/scene.py` (Lite 6 + gripper).
  `scene.Arm` doesn't check the names it looks up: a missing site silently becomes index -1. Target: one model
  builder that attaches a `Tool`, and an `Arm` that fails on a missing name.
- **The cell is described three times**: `workspace_bounds/bounds.yaml`, the constants in `pickplace/scene.py`, and
  the CAD meshes. Target: one cell description that every scene, the guard and `lite6-check` read. Reconcile only
  after the user's measurements (section 1).
- **`vision/` still holds the ball code.** The ball detector (`detector.py`), the bounce events (`events.py`), the
  window's bounce line (`preview.py`) and the replay's events (`takes.py`) are bounce's, and `track`
  (`vision/live.py`) passes the ball detector and bounce events in. What they plug into is task-neutral since U5:
  `Detector`, the event finder `TrackingPipeline` takes from its caller, and `Stereo.locate_static` for a still
  object. `Tracker3D` pairs one moving point per camera per frame. Target: the ball detector and events move to
  bounce; the stereo core stays shared.
- **Stale facts**: the simulator's camera latency default (25 ms; measured ~40 ms plus pairing); `ARM.md` and the
  older plans describe a UR10e; `spike/` scripts load the UR5e.

## 5. Checks before a commit

- `python -m pytest` and `ruff check bouncer tests` (ruff pinned to 0.17.x; `uvx ruff@0.17.7 check bouncer tests`
  if it isn't installed). No reformatter over the tree.
- A change to the bounce control path (`bounce/control/`, `bounce/sim/`, `robot/`) must leave the 200 standard drops
  unchanged drop by drop: `python -m bouncer sweep dropset --baseline results/<the latest regression folder>` (exit
  status 1 on any difference). A change meant to alter behaviour needs a result folder that shows the effect, and
  names it as `BASELINE` in `.github/workflows/ci.yml`. Ask before skipping it.
- A change to pick-and-place: `python -m bouncer pick-demo --check` still ends with the can on its mark and no
  contacts other than gripper-can and can-plate (it exits 1 if not; the tolerances are `CHECK_*` in
  `bouncer/pickplace/demo.py`).
- CI (`.github/workflows/ci.yml`) runs pytest and ruff on every push, and the drop set and `pick-demo --check` when
  a file they depend on changes (`.github/changed_jobs.py`; `tests/test_ci_paths.py` checks its patterns against
  the imports). CI doesn't replace the checks above: run them before committing.
- Docs follow the code in the same commit: `docs/architecture.md` (layers and contracts), the README's command
  table, `docs/measurements-to-verify.md` for physical values.

## 6. Branches and commits

- `main` is the one line of work. Do new work on a short-lived branch off `main` and merge it back; no long-lived
  parallel lines. The old lines are kept as tags `archive/*`.
- Commit messages say what changed and why, and name the evidence (test, result folder) for any change in
  behaviour. Pushing, deleting branches or tags, and rewriting history need the user's go-ahead.
- **Worktrees** for work in parallel: one per branch, `git worktree add ../<repo>-<lane> -b <lane>/<topic> main`.
  Run commands there as `python -m bouncer` from the worktree's root (the `bouncer` console script runs the
  checkout it was installed from). Point `BOUNCER_DATA` at the main checkout and `BOUNCER_MENAGERIE` at its
  `third_party/mujoco_menagerie`, so every worktree reads one copy of the calibrations, takes, cell meshes and arm
  models (`bouncer/paths.py`). A Windows interpreter started from WSL also needs
  `WSLENV=BOUNCER_DATA/p:BOUNCER_MENAGERIE/p`.

## 7. Parallel work

Three lanes run at the same time, worked by people and by Claude sessions (`docs/adr/0002-parallel-lanes.md`,
status "proposed"). Each lane owns one directory, and a `CLAUDE.md` there gives the lane's scope, its check, what it
must not touch and its open debt. Claude Code reads it when it works on files in that directory.

| Lane | Branches | Owns | Its check |
|---|---|---|---|
| Stereo | `stereo/…` | `bouncer/vision/`; the camera commands in `bouncer/tools/` (`cam_check`, `detect_tune`, `latency_check`, `fit_transform`) | `pytest`: the tracker golden test, the synthetic stereo rig, the vision contracts |
| Pick-and-place | `pickplace/…` | `bouncer/pickplace/` | `python -m bouncer pick-demo --check` |
| Bounce | `bounce/…` | `bouncer/bounce/` | the 200 standard drops, unchanged drop by drop (section 5) |
| No lane | `shared/…` | `bouncer/robot/`, the shared modules, the other tools, the dispatcher in `bouncer/__main__.py`, `tests/test_architecture.py`, `.github/` | all three |

- **One branch per piece of work, in its own worktree** (section 6), off `main` and merged back within days. Before
  merging, bring `main` into the branch (rebase or merge), run the lane's check and section 5's, then fast-forward
  `main`. If `main` moved meanwhile, do it again. A lane's commits update the docs they affect, root docs included.
- **Shared PRs.** A change outside the lane's directory (`robot/`, a shared module, another lane's directory, the
  architecture test) is its own `shared/` branch, in three steps: add the new API beside the old one, move the
  callers, remove the old one. It passes all three lanes' checks and is merged before the lane builds on it. At
  most one shared branch per layer is open at a time (look at `git branch -a` first), so two lanes never edit the
  same files. Code one task has and the other now needs moves down a layer this way (section 3).
- **Files every lane adds to are grouped by lane**, so lanes add in different places: `COMMANDS` in
  `bouncer/__main__.py` and the README's command table (a command for any task goes in the "any task" group),
  `docs/architecture.md` section 12 (one part per lane), `docs/measurements-to-verify.md` (by area). Tests are one
  file per module in `tests/`. Adding a row in the lane's own group is lane work; changing the dispatcher isn't.
- **Hardware is booked one lane at a time**: one arm, one cell, two cameras. Lanes work in simulation, against the
  fake SDK, the synthetic stereo rig and recorded takes. Runs on the real arm stay with the user (section 1).
- **Calibrations are never overwritten.** Each calibration is a new `calib/<session>/` folder; never edit or delete
  an existing one. Moving or refocusing a camera makes every lane's calibration stale: tell the user.
- **Physical values** (section 1) hold up both arm lanes: the base frame's direction and the cell's dimensions are
  on their critical path, and only the user's measurement settles them.
