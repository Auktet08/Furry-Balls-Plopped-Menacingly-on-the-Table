# The pick-and-place lane: `bouncer/pickplace/`

The Lite 6 with the xArm Gripper lifts the can off the travel plate and sets it down on its mark. Simulation only
so far. The root `CLAUDE.md` holds the rules for the whole repository; this file adds the lane's own. Branches are
`pickplace/<topic>`, each in its own worktree (root sections 6 and 7).

## What the lane owns

- `scene.py`: the MuJoCo scene, with the Lite 6 and the gripper, the can, and the cell, whose dimensions from the
  CAD are constants here (`pick-scene`).
- `demo.py`: the plan (its own IK in `Kinematics`, straight tool lines, cell checks at every pose) and the physics
  run (`pick-demo`).
- Pick-and-place's group in `COMMANDS` (`bouncer/__main__.py`) and in the README's command table. The lane's
  settings go in this directory, with units in their names (root section 3).

## Its check

- `python -m pytest` and `ruff check bouncer tests`.
- `python -m bouncer pick-demo --check` exits 0: the can ends within the `CHECK_*` tolerances in `demo.py` (5 mm
  from its mark, 2 mm in height, 2 deg from upright) and touches nothing but the gripper and the plate. On
  2026-12-17 it ended 0.8 mm from its mark. Run it in the lab `.venv` (MuJoCo 4.1.0).
- CI runs the check on the newest MuJoCo. On 4.2.0 the can ends 8.4 mm off and the job fails; the user left it that
  way (2026-12-18).

## What it must not touch

- Bounce: never import it (root rule 3). Code both tasks need moves down a layer first (root section 3).
- `robot/`, the arm layer: point-to-point moves and the gripper are added there as `shared/` branches, against the
  `ArmBackend` contract (`tests/test_arm_backend_contract.py`), with `robot/fake_xarm.py` extended to match. Each
  one passes all three lanes' checks.
- The cell's frame: this scene puts the base's +x into the case, while `workspace_bounds/bounds.yaml`, bounce and
  `lite6-check` assume +y. Don't settle it in code; the user's measurement decides (root section 1). A new physical
  value gets a row in `docs/measurements-to-verify.md`.

## Open debt (root section 4)

- `demo.py` has its own `Kinematics`. Replace it with `robot/` once `robot/` has point-to-point moves and the
  gripper.
- Two arm models: this scene's Lite 6 with the gripper, and `bouncer/scene.py`'s Lite 6 with the paddle. The target
  is one model builder that attaches a `Tool`.
- The cell is described three times: `bounds.yaml`, this scene's constants and the CAD meshes. It gets one
  description once the user has measured it.
- The can's position should come from the stereo lane's `Stereo.locate_static`, not from a constant.
