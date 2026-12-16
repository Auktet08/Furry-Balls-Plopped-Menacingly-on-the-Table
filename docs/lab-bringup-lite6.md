# Lite 6 bring-up checklist (first day on the real arm)

Each step only needs the ones before it. Stop at the first step that doesn't pass. Commands run from the
repository root inside WSL2 on the lab machine; `.venv` is the control venv (mujoco, numpy, xarm-python-sdk),
`.venv-calib` the camera venv (cv2, aniposelib).

**Never press Home or Zero in UFACTORY Studio with the paddle mounted.** At all-zero joints the flange points down
154 mm above the base, which puts the paddle face at z = -37 mm, inside the frame rail. Jog the arm by hand (Studio,
manual mode) to somewhere near the start pose instead (`lite6_check` prints it).

## 0. Setup

```bash
git submodule update --init third_party/mujoco_menagerie
.venv/bin/pip install mujoco numpy pytest xarm-python-sdk
.venv/bin/python -m pytest sim/tests                       # all pass, no hardware needed
```

Copy the stereo calibration session (`calib/20261213-161233`, not in git) onto the lab machine for track3d.

## 1. Network and the read-only check

- Find the arm's IP address (Studio) and check `ping <ip>`. Put it in `Lite6Config.ip` (sim/config.py) or pass
  `--ip` every time.
- `.venv/bin/python -m sim.lite6_check --ip <ip>`. This connects, reads and disconnects only. It must end with
  **VERDICT: PASS**:
  - the arm is a Lite 6 with no controller error;
  - its TCP pose matches the MuJoCo model within 5 mm and 1°, at the current pose and at ±30° on every joint (the
    controller's own FK, no motion): joint zeros and directions agree;
  - the RPY convention check shows Rz·Ry·Rx (if not: `Lite6Config.set_tcp_offset=False`, or fix `rpy_to_matrix`
    in sim/lite6_backend.py);
  - the start move preview clears the cell's keep-out boxes.
- Note the start pose it prints (q_start). J3 can travel up to ~260°, so expect the first move to be long.

## 2. First motion: the slow move to the start pose, then holding

```bash
.venv/bin/python -m sim.live --backend lite6 --ip <ip> --seconds 10
```

It asks before moving. connect() clears warnings (not errors), enables the arm, sets the payload (0.25 kg) and the
paddle-face TCP, moves to the start pose at 15°/s in Mode 0, checks it arrived, switches to Mode 1 and streams the
park pose (no ball points: the loop stays parked). Check:
- in Studio: TCP about [0, 400, 250] mm, roll and pitch about 0, yaw about 45°; payload 0.25 kg;
- the summary line: tick lateness p99 well under 4 ms, 0 skipped ticks;
- the arm stops (state 4) at the end. Ctrl+C at any time stops it too.

## 3. Scripted motion and the lag fit

```bash
.venv/bin/python -m sim.motion_test --backend lite6 --ip <ip> --scale 0.25
.venv/bin/python -m sim.motion_test --backend lite6 --ip <ip>          # full: 2 cm sines up to 2.5 Hz, 3° tilt
.venv/bin/python -m sim.fit_lag sim/results/<stamp>-motion-lite6/cycles.npz
```

This runs the default config (the bouncing config, shaper on). The segments up to 2 Hz stay inside the datasheet's
20 rad/s²; the 2.5 Hz one moves the paddle at the shaper's 5 m/s², which asks ~24 rad/s² of joint 2, so at the
default `control.guard.qdd_max=20` the guard holds it back (`guard acted on` > 0 is expected there).

The guard limit decides 53% vs 62.5% in sim (sim/README.md, "The guard's joint clamp"). To try 25, run the full
motion test again with `--set control.guard.qdd_max=25`. Watch for controller C-codes; in the cycle log, q_actual
should follow q_cmd through the 2.5 Hz segment. Only if both are clean, add `--set control.guard.qdd_max=25` to the
bouncing runs (or put it in the saved config).

fit_lag prints the arm's lag (dead time + 2 × filter tau) and the `--set` lines that put it into the sim and the
mirror:
- re-run the standard drops with them: `.venv/bin/python -m sim.sweep dropset --set arm.lag=... --set
  arm.dead_share=... --set control.mirror.tau_lag=...`;
- if the pass rate holds, save that config (`sim/results/<stamp>-dropset/base_config.json`) and pass it to
  `sim.live --config` from now on.

## 4. Camera-to-base transform

Follow the procedure in `sim/fit_transform.py`'s docstring: a ball resting in a ring on the face at 6–10 arm poses,
a 2 s track3d take at each, its median point (`fit_transform --median`), and the base point from the model's FK.
Expect an rms of 1–3 mm. Then check one more pose against `live_send`'s "first point sent" line.

## 5. Ghost run: real ball, simulated arm

```bash
.venv/bin/python -m sim.live --backend sim --view --config <config with the fitted lag>
.venv-calib/bin/python -m sim.live_send live --transform calib/tracker_to_base.json --config <same config>
```

Drop balls by hand over the paddle position. The viewer shows the arm the controller would drive. The run folder's
summary counts episodes and lost points (0 lost expected).

## 6. Bouncing

```bash
.venv/bin/python -m sim.live --backend lite6 --ip <ip> --config <config>
.venv-calib/bin/python -m sim.live_send live --transform calib/tracker_to_base.json --config <config>
```

Start with low drops (15 cm) straight over the face centre. After each run, look at the cycle log (guard flags,
bounce_idx, q_cmd against q_actual). If the controller reports C-codes (speed or collision trips), lower
`control.shaper.acc_z` and refit.

## If something goes wrong

- The arm stops itself (state 4) on: 5 SDK errors in a row, a controller error, a stopped or paused state, or a
  target more than 20° from the reported angles. The message says which. Clear the cause in Studio before
  re-running: the backend refuses to start with an error it didn't see happen.
- A lost network link leaves the controller holding its last target; the e-stop is the backstop.
