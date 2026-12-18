# The bounce lane: `bouncer/bounce/`

The ping-pong bouncing task: the Lite 6 keeps a ball bouncing on a paddle. The root `CLAUDE.md` holds the rules for
the whole repository; this file adds the lane's own. Branches are `bounce/<topic>`, each in its own worktree (root
sections 6 and 7).

## What the lane owns

- `control/`: the 250 Hz controller (ballistics, predictor, mirror, lateral, shaper, the loop, the cycle log). Pure,
  except `live.py`, its command (root rule 4).
- `sim/`: the simulator (world, simulated camera, impact law, arm response model, sim backend), one episode (`sim`)
  and the studies over the standard drops (`sweep`).
- `sender.py`, the vision process's command line (`send`), and `ball_link.py`, the UDP contract between the two
  processes.
- `config.py`, bounce's settings (`ControlConfig`, `RunConfig` and the rest), and `paddle.py`, the paddle as the
  arm's tool (its `GuardLimits` and its `Tool`).
- `tools/`: `motion-test`, `fit-lag`, `r8-real`.
- Bounce's group in `COMMANDS` (`bouncer/__main__.py`) and in the README's command table.

## Its check

- `python -m pytest` and `ruff check bouncer tests`.
- The 200 standard drops, unchanged drop by drop:
  `SIM_PROCS=16 python -m bouncer sweep dropset --baseline results/<the latest regression folder>`. On 2026-12-18
  that folder is `results/20261218-032655-ball-drag-regression` (147/200).
- A change meant to alter the drops brings a result folder that shows the effect. That folder becomes the next
  baseline; name it in the commit message.
- CI runs the drop set when bounce, `robot/`, the shared modules, the cell or the menagerie pin change, against the
  `BASELINE` named in `.github/workflows/ci.yml`, with NumPy and its OpenBLAS held to the lab machine's AVX2
  routines. Since then CI's drops have matched the lab's to the last digit (2026-12-18, on an AMD EPYC runner; an
  Intel Xeon runner not yet seen since the last fix). Run the drops locally before committing all the same.
- Values that feed the drops should come out the same on any CPU: NumPy's `hypot` didn't (`bouncer/scene.py` uses
  `math.hypot`). If CI's drops differ from the lab's while the local run is identical, look for such a function
  first.

## What it must not touch

- The two processes stay apart (root rule 3): `sender.py` imports no `control/`, `sim/` or `robot/`, and `control/`
  imports no `vision/` or `sender.py`. The vision process runs in `.venv-calib` (the cameras are on Windows), the
  control process and the simulator in `.venv`.
- `robot/`, `vision/`, the shared modules and pick-and-place: changes there are a `shared/` branch (root section 7).
  The paddle code still sitting in those layers moves here through such a branch.
- Never run `live --backend lite6` or `motion-test --backend lite6`: the user runs them, at the arm (root section 1).
- The control state has one writer per field: `control/loop.py`'s docstring says which module owns what.

## Open debt (root section 4)

- `robot/backend.py` still has `send_pose_guarded(PaddlePose)`, the adapter. Move the loop to `send_tcp_pose` with a
  general `Pose`, remove the adapter, then move `PaddlePose` here from `bouncer/geometry.py`. The drops must stay
  identical: U5 kept the `PaddlePose` path because converting to a `Pose` rounds differently.
- `bouncer/scene.py` (paddle and ball) and the paddle's settings in the shared configs (`GuardConfig`'s `box_*` and
  `tilt_max_deg`, `Lite6Config`'s payload) belong here. Moving the config fields changes the saved-config format:
  plan the migration.
- The ball detector and the bounce events live in `vision/` (`detector.py`, `events.py`, the window's bounce line,
  the replay's events). The stereo lane moves them here, as a shared branch.
- `tools/lite6_check.py` reads `RunConfig`, and `tools/fit_transform.py` uses the paddle face as its target.
- The simulated camera's latency default is 25 ms, against ~40 ms measured plus pairing. Changing it changes the
  drops, so it needs a result folder. `bouncer sweep levels` already runs them at 55 ms (level L4): 111/200.
- The real ball's drag is unmeasured, and the controller's ball model assumes the sim's (`ControlConfig.ball_drag`,
  kd 0.131 /m). Check it on the first 3D takes with `bouncer r8-real --pred-drag` (`docs/measurements-to-verify.md`).
- No outlier gate on ball points: one point 5 cm off the arc ends a flight. Decide it on the first 3D takes
  (`docs/plans/2026-12-18-0215-feat-bounce-sim-levels-plan.md`, U2).
- The paddle mount (2026-12-18): in the model the handle runs into link5's housing at every joint 6 angle. The row
  is in `docs/measurements-to-verify.md`.
