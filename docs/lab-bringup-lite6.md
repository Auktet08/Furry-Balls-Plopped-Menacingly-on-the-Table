# Lite 6 bring-up checklist (first day on the real arm)

Each step only needs the ones before it. Stop at the first step that doesn't pass. Commands run from the
repository root; `.venv` is the control venv (mujoco, numpy, xarm-python-sdk), `.venv-calib` the camera venv (cv2,
aniposelib). Every command is `python -m bouncer <command>`. The cameras work only on native Windows
(spike/README.md), so `bouncer send live` runs there. Run the control process (`bouncer live`, `motion-test`,
`lite6-check`) on Windows too unless there is a reason not to: one clock and plain `127.0.0.1`. (From WSL2 it also
works: WSL mirrored networking, or `bouncer send ... --host <WSL address>` and `bouncer live --bind 0.0.0.0`; link
version 2 maps the clocks. On Windows `.venv/bin/python` is `.venv\Scripts\python`.)

**Never press Home or Zero in UFACTORY Studio with the paddle mounted.** At all-zero joints the flange points down
154 mm above the base, which puts the paddle face at z = -37 mm, inside the frame rail. Jog the arm by hand (Studio,
manual mode) to somewhere near the start pose instead (`lite6-check` prints it).

## 0. Setup

```bash
git submodule update --init third_party/mujoco_menagerie
.venv/bin/pip install -e ".[control,dev]"                  # the package, MuJoCo, PyYAML, the xArm SDK, pytest
.venv/bin/python -m pytest                                 # all pass, no hardware needed
```

Cameras, on Windows in the camera venv (each command's `--help` and docstring say more):

```bash
.venv-calib/bin/pip install -e ".[vision]"                 # the package, and the camera finder by USB port
.venv-calib/bin/python -m bouncer cam-check                # both cameras side by side: frame rate, camA left, focus
.venv-calib/bin/python -m bouncer detect-tune              # the detector's cutoffs (config/detect_params.json)
.venv-calib/bin/python -m bouncer latency-check            # glass-to-stamp latency: note the median for
                                                           # send --stamp-latency-ms
.venv-calib/bin/python -m bouncer track --headless --background --seconds 60
```

The last one is the tracker without its window: a status line every 2 s with points per second, the points' age
at send (p50) and the tracker's cost per frame. Toss the ball through both views until the line shows
`camB delay <x> ms` (the lock); the window (`bouncer track`) shows the same.

Copy the stereo calibration (`calib/<session>`, not in git) onto the lab machine. The tracker uses the newest
session that has `calibration.toml` and `world_frame.npz` (or `--session`), and refuses one calibrated at another
capture mode than the cameras deliver. The cameras capture 800×600 since 2026-12-16 and the earlier sessions were
calibrated at 1280×800, so calibrate the 800×600 mode first (docs/plans/anipose-setup.md).

## 1. Network and the read-only check

- Find the arm's IP address (Studio) and check `ping <ip>`. Put it in `Lite6Config.ip` (bouncer/config.py) or pass
  `--ip` every time.
- `.venv/bin/python -m bouncer lite6-check --ip <ip>`. This connects, reads and disconnects only. It must end with
  **VERDICT: PASS**:
  - the arm is a Lite 6 with no controller error;
  - its TCP pose matches the MuJoCo model within 5 mm and 1°, at the current pose and at ±30° on every joint (the
    controller's own FK, no motion): joint zeros and directions agree;
  - the RPY convention check shows Rz·Ry·Rx (if not: `Lite6Config.set_tcp_offset=False`, or fix `rpy_to_matrix`
    in bouncer/robot/lite6.py);
  - the start move preview clears the cell's keep-out boxes.
- Note the start pose it prints (q_start). J3 can travel up to ~260°, so expect the first move to be long.

## 2. First motion: the slow move to the start pose, then holding

```bash
.venv/bin/python -m bouncer live --backend lite6 --ip <ip> --seconds 10
```

It asks before moving. connect() clears warnings (not errors), enables the arm, sets the payload (0.18 kg, the JOOLA racket) and the
paddle-face TCP, moves to the start pose (the nominal face pose, [0, 400, 250] mm) at 15°/s in Mode 0, checks it
arrived, switches to Mode 1 and streams. With no ball points the loop eases the paddle 2.5 cm straight down to the
park pose, where it waits for a drop (the mirror's own pose for a ball at the target apex), and holds it. Check:
- in Studio: TCP about [0, 400, 225] mm after the first half second, roll and pitch about 0, yaw about 45°;
  payload 0.18 kg;
- the summary line: tick lateness p99 well under 4 ms, 0 skipped ticks;
- the arm stops (state 4) at the end. Ctrl+C at any time stops it too.

## 3. Scripted motion, the lag fit, and the acceleration probe

```bash
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <ip> --scale 0.25
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <ip>      # full: 2 cm sines up to 2.5 Hz, 3° tilt
.venv/bin/python -m bouncer fit-lag results/<stamp>-motion-lite6/cycles.npz
```

This runs the default config (the bouncing config, shaper on). Every default segment stays inside the datasheet's
20 rad/s² (the 2.5 Hz one asks ~18.5 of joints 2 and 6), so the guard should hardly act, and in the per-segment
report each worst error should be close to its "lag alone" share.

`fit-lag` prints the arm's lag (dead time + 2 × filter tau) and the `--set` lines that put it into the sim and the
mirror. It takes the report's age (~5 ms: the SDK's angles come from a 100 Hz report) off the dead time by itself for
a `-lite6` run folder. In sim, a real lag of 50 ms against the 40 the controller assumes costs 3 of 200 drops.
- re-run the standard drops with them: `.venv/bin/python -m bouncer sweep dropset --set arm.lag=... --set
  arm.dead_share=... --set control.mirror.tau_lag=...`;
- if the pass rate holds, save that config (`results/<stamp>-dropset/base_config.json`) and pass it to
  `bouncer live --config` from now on.

### How much joint acceleration does the arm follow? (sets `control.guard.qdd_max`)

This is the setting that matters most in sim. Bouncing asks up to ~24 rad/s² of joint 2, and the pass rate climbs
with the limit (guard and simulated arm at the same value, today's defaults; docs/control-and-simulation.md, "Joint
acceleration"):

| limit, rad/s² | 20 | 22 | 25 | 30 |
|---|---|---|---|---|
| pass of 200 | 147 | 176 | 191 | 196 |

The datasheet says 20 (1145°/s²). How the controller treats more in Mode 1 (follows, clamps, or trips with a C-code)
is not documented, and the sim's worst case is a hard clamp at exactly the guard's limit: then 2 ms of timing
jitter makes the arm overshoot and swing (in the probe below, 16° of tracking error where the lag explains 4°). An
arm that follows what the guard sends does far better at the same limit (guard 20: 183/200 against 147).

```bash
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <ip> --probe                              # guard 20
.venv/bin/python -m bouncer motion-test --backend lite6 --ip <ip> --probe --set control.guard.qdd_max=25
```

The probe runs 2 cm strokes at 2.75 and 3 Hz (~22 and ~27 rad/s² asked of joints 2 and 6), with the shaper's
vertical limit lifted for the run, so the guard's limit is what holds the joints back. Read each segment's line:
"peak joint accel" (what was commanded) and "worst error ... vs ... lag alone". On the simulated arm: 3.0 vs 3.2°
when it follows; when it clamps at that limit, 17 vs 4° in the 3 Hz segment (sometimes still moving in the hold
after), but not on every run: of three identical runs at guard 20 one stayed at 3.75 vs 4.2°. The swing depends on
how the timing jitter falls. **Run the probe three times at each value**, and count a value clean only if all three
are.

Decide:
- **clean at 25** (in all three runs: errors near the lag share, no C-codes, the hold after is still): bounce with
  `--set control.guard.qdd_max=25` (sim: 191/200; no margin below what the arm follows is needed, 22 and 23 in front
  of an arm that does 25 pass 187);
- **clean at 20, not at 25**: probe 22 the same way; bounce with the highest clean value, never above it;
- **not clean even at 20** (the error several times the lag share in the 2.75 and 3 Hz segments): the arm clamps at
  or below the datasheet value. This is the case the sim's defaults model (147/200). Keep 20: a lower guard does
  not help in sim (18: 124/200). Note the C-codes or the error ratio for the record.

Put the chosen value into the saved config with the fitted lag.

## 4. Camera-to-base transform

Follow the procedure in `bouncer/tools/fit_transform.py`'s docstring: a ball resting in a ring on the face at 6–10
arm poses, a 2 s take at each (`bouncer track`, SPACE starts and stops it), its median point (`bouncer fit-transform
--median`), and the base point from the model's FK. Expect an rms of 1–3 mm. Then check one more pose against
`bouncer send`'s "first point sent" line.

## 5. Ghost run: real ball, simulated arm

```bash
.venv/bin/python -m bouncer live --backend sim --view --config <config with the fitted lag>
.venv-calib/bin/python -m bouncer send live --transform calib/tracker_to_base.json --config <same config>
```

Drop balls by hand over the paddle position. The viewer shows the arm the controller would drive. The run folder's
summary counts episodes and lost points (0 lost expected). Add `--stamp-latency-ms <latency-check median>` to `send`,
and `--headless` to run the tracker without its window. When `send` stops it prints the points' age at send (p50,
p99): the sim's `camera.latency` for this setup is the glass-to-stamp latency plus that p50
(docs/architecture.md, section 3).

## 6. Bouncing

```bash
.venv/bin/python -m bouncer live --backend lite6 --ip <ip> --config <config>
.venv-calib/bin/python -m bouncer send live --transform calib/tracker_to_base.json --config <config>
```

Start with low drops (15 cm) straight over the face centre. After each run, look at the cycle log (guard flags,
bounce_idx, q_cmd against q_actual). If the controller reports C-codes (speed or collision trips), lower
`control.shaper.acc_z` and refit.

## If something goes wrong

- The arm stops itself (state 4) on: 5 SDK errors in a row, a controller error, a stopped or paused state, or a
  target more than 20° from the reported angles. The message says which. Clear the cause in Studio before
  re-running: the backend refuses to start with an error it didn't see happen.
- A lost network link leaves the controller holding its last target; the e-stop is the backstop.
