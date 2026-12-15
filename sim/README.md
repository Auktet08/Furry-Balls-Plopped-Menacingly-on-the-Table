# sim/ — MuJoCo bounce simulation

A simulation of a robot arm (now the UFACTORY Lite 6; before that the UR10e) bouncing a ping-pong ball on a paddle, built so the lab weekend needs no tuning on the
arm: Saturday's measured arm lag and paddle restitution pick a stored parameter set that has already been
tested here against hand-dropped balls.

The controller never sees the true ball. It sees a simulated camera stream (frame rate, noise, jitter, late
frames, latency, calibration error, frames hidden near contact) fed through the live event code
`spike/events.py`. The arm follows its commands through a servoJ-like lag model. Ball–paddle impacts use an
exact impact law, so restitution is a parameter that can be swept.

Built in one autonomous session on 2026-12-13 from `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`.

> **Update 2026-12-15: the sim is built around a UFACTORY Lite 6.** It is the default arm, with a light handle
> clamp instead of the Hand-E. Read [Lite 6](#lite-6-2026-12-15) first. At the Lite 6's datasheet joint
> acceleration the mirror law as tuned on the UR10e keeps the ball up in 0/200 drops. With a new target shaper
> and working point it keeps it up in **155/200** (199/200 without the command path's dead-time jitter). The
> UR10e setup is still there (`--arm ur10e`), and the controller's tests run on it.
>
> **Update 2026-12-14: the lab arm is a UR10e.** The sim now runs the UR10e by default. Read
> [UR10e: the lab arm](#ur10e-2026-12-14-the-lab-arm) first: it has the current numbers. Every section after it
> was built and run on the UR5e, and its numbers are the UR5e's (those runs still repeat exactly).
>
> **Update 2026-12-14 (third pass): the paddle now mirrors the ball.** The rhythm (a steady stroke plus trims)
> is gone as the controller and kept only as a baseline. Read [Third pass: mirror law](#third-pass-2026-12-14-mirror-law)
> first; the sections after it are history unless they say otherwise. Sections 1–4 (physics, scene, command path,
> camera) apply to both.
>
> **Update 2026-12-14: the sim now uses the lab's setup, a standard flat paddle held by its handle in a
> Robotiq Hand-E.** See [Gripper-held standard paddle](#gripper-held-standard-paddle-2026-12-14) first: it
> replaces the working pose, the curvature advice and the headline numbers. The
> [second pass](#second-pass-2026-12-14-why-runs-fail-two-review-findings-two-lab-numbers) after it explains why
> runs fail, closes the two open review findings, and gives the lab two protocol numbers (release timing, face
> tilt). Sections 1–8 describe the first version (a disc on the flange) and their numbers come from it, unless
> that section says otherwise.

Everything ran on the MacBook (Apple Silicon, 12 cores; 10 worker processes). Every number below names the
result folder it came from (`sim/results/...`).

## Contents

0. [Lite 6 (2026-12-15)](#lite-6-2026-12-15), then
   [UR10e (2026-12-14): the lab arm](#ur10e-2026-12-14-the-lab-arm), then on the UR5e:
   [Third pass (2026-12-14): mirror law](#third-pass-2026-12-14-mirror-law) and
   [Real flights through the mirror's predictor](#real-flights-through-the-mirrors-predictor-2026-12-14),
   [Live pipeline with the arm simulated](#live-pipeline-with-the-arm-simulated-2026-12-14), then (history: rhythm)
   [Gripper-held standard paddle (2026-12-14)](#gripper-held-standard-paddle-2026-12-14)
   and [Second pass (2026-12-14)](#second-pass-2026-12-14-why-runs-fail-two-review-findings-two-lab-numbers)
1. [How to run](#how-to-run)
2. [Physics core: impact law and drag](#1-physics-core-impact-law-and-drag)
3. [Scene, working pose, IK, envelope](#2-scene-working-pose-ik-envelope)
4. [Command-path model (servoJ-like)](#3-command-path-model-servoj-like)
5. [Camera model and events](#4-camera-model-and-events)
6. [Stroke and the run loop](#5-stroke-and-the-run-loop)
7. [The staged controller and its ladder record](#6-the-staged-controller-and-its-ladder-record)
8. [Prediction-error tolerance (the tracking gate)](#prediction-error-tolerance-the-tracking-gate)
9. [Sweep and stored parameter sets](#7-sweep-and-stored-parameter-sets)
10. [Refinement](#8-refinement)
11. [Results summary](#results-summary)
12. [Decisions taken while the user was away](#decisions-taken-while-the-user-was-away)
13. [Not done / open](#not-done--open)

## Lite 6 (2026-12-15)

The sim's arm is now the **UFACTORY Lite 6** (user, 2026-12-15), from the Menagerie model `ufactory_lite6`
(derived from UFACTORY's `xarm_ros2` URDF). The camera model, command-path model and drops are unchanged. The
mirror law is unchanged too, but on the Lite 6 its target now passes through a **target shaper** that keeps the
joints inside the arm's acceleration limit (§4). The UR10e and UR5e stay selectable, and every config saved for
them still loads and runs as before (shaper off).

**Headline:** at the Lite 6's datasheet joint acceleration (20 rad/s²) the mirror law as tuned on the UR10e keeps
the ball up in 0 of 200 drops. With the shaper and a new working point it keeps it up in **155 of 200**. The
UR10e got 162/200 at the same 20 rad/s². Almost all of the rest is the command-path model's dead-time jitter: with
it off, 199/200.

### 1. What changed in the model

| | Lite 6 (default) | UR10e (before) |
|---|---|---|
| Reach | 440 mm, shoulder to wrist centre at full stretch (0.444 m in the model) | 1300 mm |
| Reach rule | wrist centre (joint 5) ≤ 0.42 m from the shoulder (elbow bent ≥ ~30°) | flange ≤ 1.30 m from the shoulder |
| Elbow rule | joint 3 at least 10° inside its limits (−3.5°…300°) | ±160° |
| Wrist-2 rule | joint 5 ≥ 20° from 0 and ≥ 10° inside ±124° | wrist 2 ≥ 20° from 0 and ±180° |
| Joint limits | new `limits` margin: every joint inside the model's range (J2 ±150°) | (always large) |
| Inner cylinder | 0.12 m | 0.30 m |
| Joint speed clamp | 180°/s on all six | 120°/s base and shoulder, 180°/s the rest |
| Joint acceleration clamp | **20 rad/s²** (UFACTORY's joint-motion limit, 1145°/s²) | 40 rad/s² (placeholder) |
| Paddle mount | `clamp`: a light handle clamp on the flange (design only, ~80 g) | `hande`: Robotiq Hand-E |
| Working point | face at (0, 0.40, 0.25) m, handle at 45° | (0, 1.15, 0.30) m, handle at 90° |
| Target shaper | on: vertical 5 m/s², sideways 0.5 m/s², tilt 1 rad/s², speed 0.5 m/s | off |

Sources: docs.lite6.ufactory.cc, "Preface" (joint ranges, joint speed 180°/s, joint acceleration 0–1145°/s²,
TCP speed 0–500 mm/s) and "Technical Specifications" (payload 600 g, reach 440 mm, 8 kg).

- **Payload.** The Lite 6 carries 600 g. The Hand-E alone weighs 1.07 kg, so the default mount is a new
  `clamp`: a 12 mm plate on the flange and two 40 mm jaws holding the handle's last 40 mm, the same layout as
  the Hand-E but 0.11 m shorter. The clamp (~80 g) plus the paddle (~170 g) is about 250 g, with its centre of
  mass ~0.12 m from the flange. That clamp is a design made for the sim, not a part that exists. The Lite 6's own
  gripper can't hold a 24 mm handle.
- **Elbow.** The Lite 6's joint 3 runs −3.5°…300°, so it doesn't wrap at ±180°. The new `Arm.wrap` turns angles
  into each joint's range where it can.
- The UR rules are unchanged: for the UR arms the new per-arm numbers give the same margins as before, and the
  `limits` margin is never their smallest.

### 2. Working pose

Searched with `scene.search_working_pose` (32 IK seeds per point, every pose checked over the stroke range:
±6 cm vertical, ±5 cm sideways, ±6° tilt) on 0.25–0.55 m out × 0.10–0.40 m high, for headings 0°, ±45°, ±90°,
±135° and 180°. Each pose was then ranked by how much joint acceleration a unit of paddle acceleration costs
there (the largest entry of the inverse Jacobian's column, orientation held). These were scratch scripts, run in
the session and not stored as a folder.

| Face centre, handle heading | Joint angles (deg) | Worst margins over the stroke range | rad/s² per m/s², vertical / radial / sideways; per rad/s² tilt | Jacobian condition |
|---|---|---|---|---|
| **(0, 0.40, 0.25) m, 45°** (chosen) | −50.9, −32.4, 260.1, 87.7, 84.5, 112.6 | elbow 18.5°, wrist 2 20.1°, limits 28.5°, reach 0.08 m, inner 0.13 m, ball column 7.8 cm | 3.5 / 4.6 / 3.7; 1.4 | 13.4 |
| (0, 0.50, 0.25) m, 90° (first choice) | 90.0, 24.5, 45.7, −180.0, 68.8, 180.0 | elbow 25°, wrist 2 12.7°, limits 22.7°, reach 0.11 m, inner 0.14 m, ball column 7.7 cm | 4.1 / 5.5 / 4.4; 2.0 | 13.2 |

- **Why the first pose was costly.** With the handle pointing straight out, raising the paddle with the shoulder
  also tips it, and joint 5 must tip it back. Joint 5 sits about halfway out to the face, so the two moves mostly
  cancel: the lever is about 0.25 m, not 0.5 m.
- No pose is much better: every pose with positive margins costs 3–4 rad/s² per m/s² vertically. The chosen one
  costs 13–31% less than the first choice in every direction and has better margins (wrist 2 20.1° instead of
  12.7°). The 135° heading is its mirror image and scores the same.
- **The arm looks unusual in this pose:** the base turns to −51°, the upper arm leans back, and the elbow folds
  over the top (joint 3 at 260°) to reach forward. It is inside every limit. In the lab, check that pose against
  the camera bar and the table.
- The workspace is small: the paddle face is 0.19 m along the handle from the flange.

### 3. Without the shaper: 0/200

The mirror law as tuned on the UR10e, at the first pose (standard 200 drops, seed 0):

| `qdd_max` (rad/s²) | Nominal 200 drops | Runs with a clamp acting | Failures | Folder |
|---|---|---|---|---|
| 20 (Lite 6 datasheet) | **0/200** | 200 | walk-off 161, apex runaway 37, dead ball 2; median survival 1.3 s | `20261215-142128-lite6-mirror-dropset-n200` |
| 40 (the UR10e's placeholder) | 103/200 | 138 | walk-off 53, apex runaway 38, off-band 6, dead ball 1, period doubling 1 | `20261215-142317-lite6-mirror-dropset-n200-qdd40` |
| 40, for comparison: UR10e | 200/200 | 20 | none | `20261214-061332-ur10e-mirror-dropset-n200` |

Single nominal runs over 5 seeds at 25, 30, 35 and 40 rad/s² passed 0, 0, 2 and 5 of 5 (scratch runs, not
stored). Six other working poses also failed at 20 rad/s².

**Where the acceleration goes.** Nominal run, clamps removed, joint acceleration after the command path
(scratch measurements). The mirror on its own (stage 1) asks the Lite 6 for peaks of 77 rad/s² on joint 2 and
70 on joint 5; the UR10e needs 26. The full ladder asks for up to 90. The mirror's own path needs only about
alpha·g ≈ 1 m/s² plus the turn at a contact. The rest comes from corners in the target: each camera frame refits
the parabola and moves the command a little, and a new flight's fit is blended in over 50 ms. Before the arm's
smoothing, those corners reach 80 m/s² (99th percentile) and over 300 m/s² (peak). The arm's smoothing rounds
most of that off, but 30–40 m/s² is left at the paddle. That is about 30 rad/s² on the UR10e and about 3× more
on the Lite 6.

### 4. The target shaper (`sim/shaper.py`)

Our own code now shapes the paddle target (face centre x, y, z and the face normal) before the inverse
kinematics. Each component goes through an acceleration- and speed-limited tracker that never overshoots: it
follows the target exactly while the target moves within the limits, so it adds no lag and the mirror's
look-ahead needs no change. At a corner it brakes in time to land on the target. On the arm it would run in the
sending loop. It is on by default for the Lite 6 (`ControllerConfig.shape_acc`, `shape_acc_xy`, `shape_speed`,
`shape_tilt_acc`) and off for the UR arms and for every config saved before it.

- **Shaping the joints one by one was tried first and failed** (0/5 at every limit from 8 to 18 rad/s²). It
  pulls the joints out of step, so the face drifts and tilts, and the TCP still reached 0.7–1.2 m/s. Shaping the
  Cartesian target keeps the geometry.
- **Every limit adds up at the joints.** At the first pose: 4.1 rad/s² of joint 2 per m/s² vertically, 5.5 per
  m/s² radially, 2 per rad/s² of tilt. Vertical 4 / sideways 4 / tilt 20 still failed with the follow stage on,
  and the stage-1 mirror alone passed 5/5. So the sideways follow and the tilt get small limits, and the vertical
  stroke, which sets the bounce, gets most of the budget.

Tuning (standard 200 drops at 20 rad/s², seed 0; limits in m/s², m/s², rad/s²):

| Pose | Vertical / sideways / tilt | Pass | Failures | Runs with a clamp acting | Folder |
|---|---|---|---|---|---|
| 90°, (0, 0.50, 0.25) | 4 / 1 / 5 | 113/200 | walk-off 62, dead ball 14, apex runaway 10, off-band 1 | 166 | `20261215-144644-lite6-shape-A-z4xy1t5-n200` |
| 90° | 4 / 0.5 / 1 | 136/200 | walk-off 42, dead ball 14, off-band 5, apex runaway 2, period doubling 1 | 143 | `20261215-144840-lite6-shape-B-z4xy05t1-n200` |
| 90° | 3.5 / 0.5 / 1 | 93/200 | dead ball 42, off-band 33, walk-off 25, apex runaway 6, period doubling 1 | 137 | `20261215-145017-lite6-shape-C-z35xy05t1-n200` |
| 45°, (0, 0.40, 0.25) | 4 / 0.5 / 1 | 151/200 | walk-off 21, dead ball 16, off-band 9, apex runaway 2, period doubling 1 | 122 | `20261215-145201-lite6-shape-D-hd45-z4xy05t1-n200` |
| **45°** | **5 / 0.5 / 1** (default) | **155/200** | walk-off 42, apex runaway 3 | 130 | `20261215-145341-lite6-shape-E-hd45-z5xy05t1-n200` |
| 45° | 6 / 0.5 / 1 | 129/200 | walk-off 69, apex runaway 2 | 136 | `20261215-145724-lite6-shape-F-hd45-z6xy05t1-n200` |
| 45°, dead-time jitter 0 | 5 / 0.5 / 1 | **199/200** | walk-off 1 | 16 | `20261215-145557-lite6-shape-E-jitter0-n200` |

- Below 4 m/s² vertically the paddle can't make the turn at a contact in time and the bounce dies (dead ball).
  Above 5, the corners use up the joint budget again (walk-off).
- **What's left is the command path's jitter.** With the default settings, pass rate falls with the dead-time
  share, which the set draws from 0.3–0.8: 64/65 below 0.45, 49/52 at 0.45–0.6, 31/41 at 0.6–0.7, 11/42 at
  0.7–0.8. The model re-draws the dead time by ±2 ms every tick, which moves each joint by (joint speed × up to
  2 ms) from tick to tick. With more dead time there is less filtering after it, and that noise reaches the
  acceleration clamp. The Lite 6's joints turn about 3× faster than the UR10e's for the same paddle motion, with
  half the acceleration budget, so it feels this several times more. With no jitter, 199/200. Whether a real
  Lite 6 in servo mode shows anything like this is not known. Its dead time, filtering and timing jitter are the
  numbers to measure first, along with whether servo mode really limits acceleration to 1145°/s².
- **TCP speed.** In the 155 passing runs the peak TCP speed has a median of 0.36 m/s, and 5 runs exceed
  UFACTORY's 0.5 m/s (up to 0.78). Without the shaper, at 40 rad/s², it was 0.43 m/s and 23 of 103. The
  shaper's own 0.5 m/s is per axis, and the command path's overshoot can still go past it.
- No envelope violations. Worst margins over the set: elbow 4.7°, wrist 2 16.1°, joint limits 14.7°, reach
  5.7 cm, inner cylinder 9.9 cm, ball column 7.8 cm. Peak grip moment 1.06 N·m.
- Not re-run on the Lite 6: the lag × e_n grid and its stored parameter sets (`params/` are all from the UR arms),
  the tilt, slip, sensitivity and tolerance studies, and the live pipeline (it runs the shaper too, but only its
  tests ran, on the UR10e).

### 5. Code changed

- `scene.py`: `ARMS` holds per arm the model, joint and body names, flange position and frame, IK seeds, and the
  envelope numbers (elbow range, wrist-2 limit, reach point and limit, inner radius). New `clamp` mount and
  `paddle_layout(mount)`. `Arm` reads the arm from the model and gets `wrap`, `qrange` and `seeds`. The envelope
  has a new `limits` margin (`limits_deg` in summaries).
- `shaper.py` (new): the per-component tracker and `TargetShaper`. `world.py` and `live.py` run it between the
  controller's target and the IK. Summaries report `shaper_active` (ticks on which it changed the target), only
  when it is on.
- `config.py`: defaults are the Lite 6 (`arm="lite6"`, `mount="clamp"`, 180°/s, 20 rad/s², face
  (0, 0.40, 0.25), heading 45°, shaper on). New `RunConfig.for_arm(arm)` and `ARM_DEFAULTS` for the UR setups.
  Configs saved before the shaper load with it off.
- `run.py` (also `sweep.py`): new `--arm lite6|ur10e|ur5e`.
- `world.py`: the model cache key includes the arm. The grip moment is reported for the clamp too.
- Tests: the controller, mirror, live, sweep and world tests run on the UR10e setup (`tests/arms.py`), as the
  controller was tuned there. The scene tests run on the Lite 6, with new ones for its defaults, joint limits,
  elbow wrap and wrist rule, plus a UR10e elbow test. New `test_shaper.py`: exact following inside the limits, no
  overshoot on a step, limits held on a jumping target, off for old configs, and a Lite 6 run that keeps the
  ball up with the shaper and loses it without. 127 tests. On a Linux machine without the local `runs/` data or
  OpenCV, 121 pass and 5 fail, the same 5 as before these changes: 3 need `runs/` or `cv2`, and 2 reproduction
  checks differ in the last digits from results stored on the Mac.
- Not changed: `ARM.md` and the plans (still the UR10e), and `spike/` (still the UR5e).

## UR10e (2026-12-14): the lab arm

**The lab arm is a UR10e, not a UR5e** (user, 2026-12-14). Everything before this section was built and run on the
Menagerie UR5e. This section switches the sim to the UR10e and re-runs the mirror law's studies on it. The
controller, the camera model, the command-path model and the drops are unchanged: only the arm, its working pose
and its joint speed limits differ. Arm facts and their sources are in `ARM.md` (rewritten for the UR10e the same
day).

### 1. What changed in the model

| | UR10e (now the default) | UR5e (first three passes) | Source |
|---|---|---|---|
| Model | Menagerie `universal_robots_ur10e` (added to `third_party/`) | Menagerie `universal_robots_ur5e` | |
| Flange centre past wrist 3 (d6) | **116.55 mm**. Menagerie's `attachment_site` is at 100 mm, the UR5e's value, so the sim adds its own `flange` site | 100 mm | UR ROS2 description, `config/ur10e/default_kinematics.yaml` |
| Joint speed clamp | **120 °/s on base and shoulder**, 180 °/s on elbow and wrists | 180 °/s on all six | UR10e datasheet; `ARM.md` §3 |
| Joint acceleration clamp | 40 rad/s², the same placeholder (see section 4) | 40 rad/s² | not published for servoJ |
| Reach rule (shoulder to flange) | 1.30 m, the datasheet reach | 0.85 m | datasheet |
| Working pose | **face at (0, 1.15, 0.30) m**, handle pointing straight out | (0, 0.85, 0.30) m | section 2 |

- The arm is kinematic in the sim (its joints follow the command-path model), so link masses, joint torques and
  the Menagerie actuators play no part. A heavier arm shows up only through the joint limits, and the
  acceleration limit is a placeholder.
- `PhysicsConfig.arm` selects the arm (`scene.ARMS`). Configs saved before the UR10e have no `arm` field and load
  as the UR5e with their own face and speed clamp, so every earlier result folder still repeats exactly
  (`tests/test_sweep.py` checks four drops of the UR5e nominal set against their stored summaries).
- I first thought the UR5e's reach rule (0.85 m) could never fire, because the arm stretched flat with the wrist
  joints at zero only reaches 0.829 m. That was wrong: with the wrist joints turned it reaches 0.958 m, so the
  rule did bound something. Both arms now use their datasheet reach.

### 2. Working pose

Searched like the UR5e's: 5 handle headings × 0.50–1.15 m out × 0.10–0.55 m high, 16 IK seeds per point, every
pose checked over the whole range of paddle motion (±6 cm vertical, ±5 cm sideways, ±6° tilt)
(`results/20261214-060812-ur10e-working-pose`). Then extended to 1.35 m for headings 0°, 90° and 180°
(`results/20261214-060926-ur10e-working-pose-ext`).

- The usual score (the smallest margin) is the same for every good pose. It is set by the gripper's 7.7 cm
  clearance to the ball's space above the face, which doesn't depend on the arm. So I ranked the poses by the
  arm's own margins (elbow, wrist 2, reach, inner cylinder).
- With the handle pointing straight out (90°), the arm's margins grow with distance up to 1.20–1.25 m. Past
  1.15 m the best IK solution switches to an elbow-down configuration (shoulder lift +45°, upper arm below the
  horizontal). **I chose (0, 1.15, 0.30) m**, the best pose that keeps the elbow-up configuration of the UR5e's
  pose, at the same height:

  | Face centre | Joint angles (deg) | Worst margins over the range of motion | Jacobian condition |
  |---|---|---|---|
  | UR10e (0, 1.15, 0.30) m | −103.6, −49.6, 105.6, 124.0, −76.4, −90.0 | elbow 47°, wrist 2 52.5°, reach 0.39 m, inner cylinder 0.50 m, ball column 7.7 cm | 6.3 |
  | UR5e (0, 0.85, 0.30) m | −107.2, −58.4, 115.8, 122.6, −72.8, −90.0 | elbow 34°, wrist 2 47°, reach 0.23 m, inner cylinder 0.20 m, ball column 7.7 cm | |

- The UR5e's point (0, 0.85, 0.30) on the UR10e folds the elbow to 134° (elbow margin 15°). Headings across the
  arm (0°, 180°) keep less than 20° of wrist-2 margin beyond 0.75 m.
- The arm sits low in this pose: by bounding sphere (an overestimate of the links), wrist 1 is 5.5 cm above the
  plane the base stands on (UR5e pose: 8.5 cm). If the arm is mounted on a table at about the paddle's level,
  check the wrist's clearance to it; the mounting is lab question 16.
- As before, this is a lab-setup input: the bounce point is wherever the arm, the camera bar and the paddle end
  up, and the same search can be re-run for it.

### 3. Results (mirror law, Hand-E, flat paddle; same 200 drops, seed 0)

8 worker processes (`SIM_PROCS=8`); the user's path-check demo was running alongside (load 7–11).

| | UR10e | UR5e | Folder (UR10e) |
|---|---|---|---|
| Single nominal run | passes, 22 bounces, apex 0.247–0.255 m over the last 3 s, peak TCP 0.44 m/s, no clamp | passes, 22 bounces, 0.44 m/s | `20261214-061226-ur10e-mirror-nominal`; video `20261214-064254-ur10e-mirror-nominal-video` (frame checked: arm, gripper, paddle and ball in view) |
| Nominal drop set, 200 drops | **200/200** | 197/200 | `20261214-061332-ur10e-mirror-dropset-n200` |
| Runs with a clamp acting | 20 | 56 | same |
| Rhythm baseline, same 200 drops | 166/200 (walk-off 24, dead ball 10) | 154/200 | `20261214-063714-ur10e-rhythm-dropset-n200-baseline` |
| Grid, 8 lags × 5 e_n, flat, 50 drops/cell | **24/40 cells ≥ 95%**, mean 94.8%, 70–100% | 18/40, mean 89.2%, 58–100% | `20261214-063216-ur10e-grid-flat-mirror` |
| Likely lab region (lag 20–100 ms, e_n 0.85–0.92) | 17/18 cells ≥ 95%, mean 99.1% | 17/18, mean 97.4% | same |
| Error in the assumed lag, within 5 points | **±20 ms** (largest tested; every row 200/200) | 20 ms too short to 10 ms too long | `20261214-062157-ur10e-mirror-lagerr-n200` |
| Command jitter ±10 ms | 92% | 81.5% | same |
| Impact-point error, within 5 points | ≥ 20 mm (largest tested; 200/200) | ≥ 20 mm | same |
| Face tilt, within 5 points of a level face | ≥ 1° per axis (200/200 at every level) | ≥ 1° | `20261214-063537-ur10e-face-tilt-mirror` |
| Sensitivity | 200/200, no failures to split | 197/200 | `20261214-063629-ur10e-sensitivity-mirror` |
| Envelope violations | 0 in 2000 grid runs | 0 | grid |

Grid, pass rate in % (bold: ≥ 95%; no candidate set beat the shared default in any cell):

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 70 | 72 | 92 | 88 | 94 |
| 20 ms | **98** | **98** | **100** | **98** | **100** |
| 30 ms | **98** | **98** | **100** | **100** | **100** |
| 40 ms | 94 | **100** | **100** | **100** | **100** |
| 60 ms | 92 | **100** | **100** | **100** | **100** |
| 80 ms | 92 | 94 | **100** | **100** | 92 |
| 100 ms | **96** | 92 | **96** | **100** | **98** |
| 120 ms | 84 | 90 | 90 | 92 | 86 |

- Every cell is as good as or better than on the UR5e (by 0–22 points). The biggest gains are at e_n 0.75
  (78% → 90.5%) and 0.80 (85% → 93%), where the UR5e lost runs to apex runaways.
- What still fails: lag 10 ms (83%; mostly apex off-band, the acceleration clamp acts in 249 of 250 runs),
  lag 120 ms (88%; walk-offs) and e_n 0.75 (apex runaways). Over all 2000 runs: walk-off 41, apex off-band 33,
  apex runaway 21, period doubling 7, apex low 1.
- **Stored sets.** `params/` now holds the UR10e's 40 flat cells, all the shared default set. Each file records
  its `arm`. The UR5e's mirror sets moved to `params/ur5e/`; the rhythm's sets in `params/rhythm/` are the
  UR5e's. `sweep lookup --lag 0.045 --en 0.83 --rc 0` returns the 40 ms / 0.85 cell (100%).
- **Speeds.** Nominal drop set: peak TCP speed per run median 0.45 m/s, p90 0.55, worst 1.09 (UR5e: 0.45, 0.60,
  2.04). Peak joint speeds over the 200 runs: base 38, shoulder 73, elbow 60, wrist 1 88, wrist 2 38, wrist 3
  31 °/s. The UR10e's lower 120 °/s limit on base and shoulder is never reached here; on the UR5e, shoulder and
  wrist 1 hit their 180 °/s cap. Working 1.15 m out, the same paddle motion needs smaller joint motions.
- **A 250 mm/s TCP limit would still bite in nearly every run:** 1995 of 2000 grid runs exceed it, for a median
  3.3% of the run, and all 200 nominal runs (median 2.9% of the run).
- **Grip load.** Peak moment on the grip over the nominal set: median 0.35 N·m, worst 0.90 (UR5e 1.12). Over the
  grid, one run reaches 3.30 N·m (lag 100 ms, e_n 0.75), above the fingers' 2.00 N·m about Z; the next worst is
  1.48 N·m.

### 4. The acceleration placeholder decides more than the arm does

The command path clamps joint acceleration at 40 rad/s². That number is a placeholder: servoJ ignores its `a`
argument and UR publishes no joint acceleration limit (`ARM.md` §7.2). On a longer arm the same joint acceleration
moves the paddle faster, and a heavier arm probably accelerates its joints less, not more. So I re-ran the nominal
set with lower clamps:

| `qdd_max` (rad/s²) | Nominal 200 drops | Runs with a clamp acting | Failures | Folder |
|---|---|---|---|---|
| 40 (placeholder) | 200/200 | 20 | none | `20261214-061332-ur10e-mirror-dropset-n200` |
| 20 | 162/200 | 103 | walk-off 15, apex runaway 14, off-band 8, dead ball 1 | `20261214-063827-ur10e-mirror-dropset-n200-qdd20` |
| 10 | 8/200 | 197 | walk-off 128, apex runaway 63 | `20261214-063847-ur10e-mirror-dropset-n200-qdd10` |
| none (1e6) | 200/200 | 0 | none | `20261214-064006-ur10e-qdd-demand` |

What the mirror asks of each joint with no clamp (same 200 drops, actual joint motion after the command path;
`results/20261214-064006-ur10e-qdd-demand`, made by a scratch script that records each tick's acceleration):

| rad/s² | Base | Shoulder | Elbow | Wrist 1 | Wrist 2 | Wrist 3 |
|---|---|---|---|---|---|---|
| Per-run peak, median | 19 | 27 | 33 | 28 | 19 | 14 |
| Per-run peak, p90 | 33 | 50 | 58 | 52 | 33 | 26 |
| 99th percentile of the ticks, median run | 10 | 13 | 16 | 11 | 10 | 6 |

- The mirror needs about 10–16 rad/s² most of the time, with short peaks of 30–60 rad/s².
- Part of the collapse at 10 rad/s² is the model: once the clamp saturates it closes the whole gap every tick with
  only an acceleration limit, so it overshoots and oscillates by itself (live pipeline section). A real servoJ may
  degrade more gently, or may not.
- **So the UR10e result rests on an unmeasured number.** How fast the lab's UR10e can accelerate its joints under
  servoJ, with the gripper and paddle on, is now the first thing to measure on Saturday (origin plan R23), along
  with the lag. If it is well below 20 rad/s², the mirror's commands need smoothing or an acceleration-aware
  limit before the arm runs them.

### 5. Live pipeline on the UR10e

Same replay as the live pipeline section (taped hand-paddle take, real time on this MacBook; load 6–9 from the
user's other session):

| | UR10e ghost | UR5e ghost | UR10e handoff | UR5e handoff |
|---|---|---|---|---|
| Folder | `20261214-064125-live-ghost-ur10e-live-ghost-replay-taped` | `20261214-053726-live-ghost-replay-taped` | `20261214-064235-live-handoff-ur10e-live-handoff-replay-taped` | `20261214-054423-live-handoff-replay-taped` |
| Ticks late > 2 ms (of 32000), worst | 48, 23 ms | 27, 13 ms | 28, 18 ms | 0, 0.8 ms |
| Compute per tick p50 / p99 | 0.30 / 0.84 ms | 0.32 / 0.95 ms | 0.28 / 0.79 ms | 0.29 / 0.82 ms |
| Paddle timing, all falls, p10–p90 | **−12 … 0 ms**, 72% within ±10 ms | −33 … +28 ms, 51% | | |
| Prediction early by (median) | 5.3 ms | 5.6 ms | | |
| Peak TCP speed | 1.66 m/s | 2.18 m/s | 1.51 m/s | 2.80 m/s |
| Handoffs | | | 1 of 3 passes (the drop-like fall, 23 bounces); 2 thrown balls walk off | 1 of 3, the same fall |

- The late ticks track machine load (the replay laptop was also running the path-check detector), not the arm.
- The ghost timing tightens because the refit steps saturate the joints less: shoulder and wrist 1 peak at
  2.03 rad/s (the UR5e's hit π rad/s). The refit-blend fix proposed in the live pipeline section is still not
  adopted.

### 6. Not re-run, and why

- `r8_real` (the predictor on real flights) doesn't involve the arm.
- The rhythm's own studies (timing band, release timing, tolerance time rows, its grid and stored sets): the rhythm
  is superseded; only its 200-drop baseline was re-run, for comparison.
- Slip, parameter search, crosscheck: history, or arm-independent.
- `spike/` scripts (`sim_follow.py`, `replay_mujoco.py`, `sim_pick.py`, the path-check demo) still load the UR5e;
  they belong to other work and weren't touched.

### 7. Code changed

- `scene.py`: `ARMS` table (model file, flange d6, reach rule); `build_model` picks the arm and adds a `flange`
  site and a `reach_max` value to the model; `Arm` reads both from the model.
- `config.py`: `PhysicsConfig.arm` (default `"ur10e"`; configs without it load as `"ur5e"`),
  `CommandPathConfig.qd_max` per joint (UR10e values), `RunConfig.face` (0, 1.15, 0.30).
- `command_path.py`: the speed clamp takes one number or one per joint.
- `sweep.py`: stored parameter files record the arm.
- Tests: 117 pass, plus the one expected failure. New: UR10e flange and joint speeds, configs saved before the
  UR10e load as the UR5e; the UR5e nominal-set reproduction test now loads its stored config.

## Third pass (2026-12-14): mirror law

> **UR5e.** This section's numbers are the UR5e's; the UR10e's are in the section above.

From the third pass of `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`. The user dropped the rhythm
("we are ditching the rhythm strategy"): the paddle no longer runs a stroke on its own clock, it mirrors the ball.
The mirror law is now the default (`--strategy mirror`). The rhythm stays as the baseline (`--strategy rhythm`,
its stored sets in `params/rhythm/`), and it still reproduces its recorded runs exactly: 50 of 50 summaries in
`results/20261214-031857-rhythm-baseline-check-50` match `results/20261214-013027-hande-dropset-nominal-logs`.

Same setup as the Hand-E section below: Hand-E grip, flat standard paddle, nominal reality lag 40 ms and e_n 0.85,
and the same 200 nominal drops (seed 0) that gave the rhythm 154/200. Run on the MacBook with 6 worker processes
(`SIM_PROCS=6`, because other work was running on it).

| | Mirror law | Rhythm (baseline) | Folder (mirror) |
|---|---|---|---|
| Nominal drop set, 200 drops | **197/200 (98.5%)**: apex off-band 1, walk-off 1, apex runaway 1 | 154/200 (77%) | `20261214-035736-mirror-dropset-n200-stages1234-levelfirst` |
| Stages used | 1–4 (vertical mirror, follow, tilt, integral) | 1–5 | section 2 below |
| Grid, 8 lags × 5 e_n, flat, 50 drops/cell | **18/40 cells ≥ 95%**, mean 89%, 58–100% | 0/40, mean 67%, 12–84% | `20261214-042349-hande-grid-flat-mirror` |
| Likely lab region (lag 20–100 ms, e_n 0.85–0.92) | 17/18 cells ≥ 95%, mean 97.4% | | same |
| Error in the assumed lag, within 5 points | assumed 20 ms too short to 10 ms too long | | `20261214-040914-mirror-lagerr-n200-levelfirst` |
| Impact-point error, within 5 points | ≥ 20 mm (largest tested) | 20 mm | same |
| Face tilt, within 5 points of a level face | **≥ 1° per axis** (largest tested) | 0.5° | `20261214-042846-hande-face-tilt-mirror` |
| Peak TCP speed per run, nominal set | median 0.45 m/s, p90 0.60; passing runs ≤ 0.97 m/s; worst 2.04 m/s | median 0.67, p90 1.07, worst 1.81 m/s | `...-035736-...-levelfirst` |
| Envelope violations | 0 in 2000 grid runs | 0 | grid |

The rhythm's numbers come from `results/20261214-013111-hande-dropset-nominal-n200-baseline` (200 drops),
`results/20261214-010759-hande-grid-flat-n50-tilt20` (grid) and `results/20261214-015554-hande-face-tilt`.

### 1. The law, and the two fixes stage 1 needed

`z_paddle = z_nom − α·b(t + τ)`: b is the ball bottom's height above `z_nom`, from the current flight's fixed-g
parabola (the fit the controller already used), and τ is the assumed lag. The paddle sinks while the ball rises,
is lowest at the apex, and meets the ball at `z_nom` moving up at α times its speed. `sim/mirror.py` has the details.
- **α per flight** from the flight's energy, as in Buehler, Koditschek and Kindlmann's mirror law (restated by
  Brogliato et al. 1999, eq. 43): `α = α0 + 0.6·(H_ref − H)`, H the flight's apex, clamped to 0–0.3. A gain of
  about 1.1 per metre would correct an apex error in one bounce, and the loop goes unstable near twice that; 0.6
  is about half the one-bounce value.
- **α0 = 0.099**: the steady bounce's paddle speed over ball speed at impact, with drag (0.081 without drag).
- **`z_nom`** is the working point; the paddle travels about α·H ≈ 2.5 cm for a 25 cm apex.
- **Gaps.** While the ball is hidden near a contact, the paddle follows the predicted rebound (impact law, assumed
  e_n). When the new flight's fit takes over, the difference is blended out over 50 ms, so the command never
  steps (test: under 2 mm per 2 ms tick from 100 ms after the first contact; without the blend the step is 9 mm).

**Failure 1: the plain law at the contact.** The law reverses the paddle at the contact, from +α·v_in to −α·v_out
in one tick. Through the command path that failed twice, in a scratch diagnostic (not a result folder; the
fixed version is now a test in `tests/test_mirror.py`):
- at zero lag with a perfect camera, the arm's smoothing turned the paddle before the ball arrived: it met the
  ball at about 0.75 of the intended speed, and the joints sat in their acceleration clamp for 715 ticks in 3 s;
- at 40 ms lag the paddle was moving down at impact (−0.04 to −0.12 m/s), and the ball died at 2.5 s.

Fix: after a predicted contact the paddle keeps rising on the incoming mirror path for half the assumed lag, then
joins the rebound's mirror path along a cubic (position and speed continuous) by 0.75 of the rebound's flight.
The approach to every contact is still the plain mirror. With it, the paddle at 40 ms lag meets the ball within
5% of the intended speed (test).

**Failure 2: the start.** On the stage-1 drop set (`results/20261214-031929-mirror-dropset-n200-stage1`) the paddle
jumped onto the mirror path when the first fall was fitted. Its speed at the first impact was −0.69 to 7.28 times
the intended (p10–p90), 8 drops ran away in height, and the clamp acted in 197 of 200 runs. Fix (the plan's named
first fix): α eases (smoothstep) from the value that matches the start pose to the flight's α by the predicted
contact. In `results/20261214-032147-mirror-dropset-n200-stage1-ease` the first impact is 1.00–1.28 times the
intended speed (p10–p90), later ones 0.95–1.04, runaways drop from 8 to 2, runs with clamps from 197 to 23, and
losses at the first bounce from 10 to 0.

**The vertical mirror alone holds the height; it can't hold the ball sideways.** Stage 1 alone still passes 0/200:
198 walk-offs and 2 runaways. Every drop in the set has a TCP tilt bias of up to 1° per axis. With the bias
scaled to zero, stage 1 alone passes 98.5%; at 0.25° 2.5%; at 0.5° and 1° none
(`results/20261214-032347-mirror-stage1-face-tilt`). So the sideways stages are needed for any real grasp.

### 2. The ladder on the mirror (same 200 drops)

| Stages | Passed | Failures | Folder |
|---|---|---|---|
| 1 | 0/200 | walk-off 198, runaway 2 | `20261214-032147-mirror-dropset-n200-stage1-ease` |
| 1 + 2 (follow) | 0/200 | walk-off 199, runaway 1 | `20261214-032608-mirror-dropset-n200-stages12` |
| 1–3 (+ reflection tilt) | 11/200 | walk-off 186, dead ball 2, runaway 1 | `20261214-032635-mirror-dropset-n200-stages123` |
| 1–4 (+ integral on drift) | 182/200 (91%) | walk-off 14, dead ball 2, off-band 1, runaway 1 | `20261214-032727-mirror-dropset-n200-stages1234` |
| 1–4, first commitment level | **197/200 (98.5%)** | off-band 1, walk-off 1, runaway 1 | `20261214-035736-mirror-dropset-n200-stages1234-levelfirst` |

- **Why each stage.** Following alone can't keep up: the face's tilt bias adds sideways speed every bounce, and
  the paddle can follow only 50 mm. The reflection tilt sends the ball straight up relative to the face the
  controller assumes, but the real face is tilted, so the speed comes back every bounce. The integral on
  per-bounce drift learns that tilt. No stage was skipped. Stage 5 (timing trim) belongs to the rhythm; the
  mirror has no stroke to retime.
- **What stages 1–4 left.** 13 of the 14 walk-offs came within 1.5 s (2 bounces). They start at the first
  commitment after a drop, which comes from 4 frames of the first fall: its tilt was a median 1.25° in failed
  runs and 0.83° in passing ones. Pass rate by that first tilt: under 0.5° 97% (39 drops), 0.5–1° 94% (82),
  1–1.5° 86% (50), 1.5° or more 83% (29). The ball's sideways speed after the first impact was 0.145 m/s in the
  quick walk-offs and 0.078 m/s in passing runs. This is the second pass's open finding, unchanged.
- **Level first commitment (from an outside analysis the user pasted, 2026-12-14).** The ball falls from a hand
  with almost no sideways speed, and 4 frames can't measure what little it has: with 1.09 mm camera noise at
  120 Hz the speed error is about 0.06 m/s, about 1° of tilt. So the first commitment after a drop keeps the
  face level and only moves the paddle under the ball; later commitments tilt as before. Result: 197/200, quick
  walk-offs 13 → 0, dead balls 2 → 0, runs with clamps 64 → 56. It is the mirror's default (`level_first` in the
  controller config, `--level-first` / `--no-level-first`). The rhythm keeps its first tilt, and configs saved
  before this switch keep theirs.
- **What is left (3 drops).**
  - Two low drops (16.6 and 18.5 cm). The paddle met the ball at 3–4 times the intended speed: the ease has
    little time on a short fall. The next apex was 0.45 and 0.58 m, and the height never settled (one runaway,
    one walk-off at 2.8 s). By drop height, the first-impact speed over the intended:

    | Drop height | Drops | Median | p90 | Max | Failed |
    |---|---|---|---|---|---|
    | 15–18 cm | 20 | 1.29 | 2.56 | 4.15 | 1 |
    | 18–21 cm | 20 | 1.07 | 1.19 | 2.98 | 1 |
    | 21–25 cm | 27 | 1.07 | 1.15 | 1.89 | 0 |
    | 25–35 cm | 66 | 1.06 | 1.12 | 1.15 | 0 |
    | 35–46 cm | 67 | 1.09 | 1.29 | 3.31 | 1 |

  - One 37 cm drop survives 10 s, but with the paddle at its 50 mm follow limit, and its apex leaves the band.
- **The rest of the outside analysis was not built** (minimal first): a centring term on position with a
  residual-based integral, a wider follow (±150 mm, which would need the envelope re-checked), and a Kalman
  filter's variance to scale the tilt (the sim has no Kalman filter; the fixed-g fit stays). Add the centring
  when edge settling fails: today that is 1 drop in 200, plus the test below.
- **Settling off-centre (test, expected to fail).** A drop 20 mm off-centre on a face tilted 1°: stages 1–4 keep
  it for 10 s and stop its drift (under 1 mm per bounce), but the ball ends 78 mm from the working point and
  28 mm from the paddle's centre, with the follow at its limit. The test asking for 10 mm is marked as an
  expected failure.

### 3. Error in the assumed lag, jitter, position error, and the turn at contact

`sweep lagerr`: the 200 nominal drops per row, changing one thing per row
(`results/20261214-040914-mirror-lagerr-n200-levelfirst`, final controller).

| Row | Passed | Lost at the first bounce | Runaways |
|---|---|---|---|
| Assumed lag −20 ms (shorter than true) | **100%** | 0 | 0 |
| −10 ms | **100%** | 0 | 0 |
| −5 ms | 99.0% | 0 | 1 |
| 0 ms (the nominal set) | 98.5% | 0 | 1 |
| +5 ms | 98.0% | 1 | 1 |
| +10 ms | 95.5% | 1 | 5 |
| +20 ms | 93.0% | 4 | 7 |
| Dead-time jitter ±10 ms (default ±2 ms) | **81.5%** | 0 | 8 |
| Impact-point error 10 mm | 97.5% | 1 | 1 |
| Impact-point error 20 mm | 97.0% | 1 | 2 |

- **Gates for the lab** (R8 and the lag measurement): the assumed lag can be 20 ms short to 10 ms long and stay
  within 5 points of the 0 ms row; the predicted impact point can be 20 mm off. An error in the fit's timing acts
  like an error in the lag, so the timing gate is ±10 ms, the tighter side. The measured fixed-g predictor's
  ~8 ms plateau is inside it.
- **Erring short is safer.** An assumed lag 10–20 ms shorter than the true one passed 200/200. A longer one
  makes the paddle meet the ball early and runs the height away. Not adopted as a default: one study, and the
  nominal set already passes 98.5%.
- **Jitter is the biggest sensitivity.** With ±10 ms of dead-time jitter the pass rate falls to 81.5%: off-band 9,
  walk-off 9, runaway 8, dead ball 6. 8 runs were lost after a low bounce that the camera never saw (the
  250 ms gap in `spike/events.py`; see Not done / open). The real loop's jitter needs measuring.
- **The turn at contact costs nothing extra.** Peak actual vertical acceleration within 100 ms of a contact:
  median 5.7 m/s², worst 51; elsewhere median 6.3 m/s². The clamp acted near a contact in 40 runs and away from
  one in 42. (Accelerations over 20 ms spans; the 2 ms tick-to-tick values spike with the jitter.)
- **Before the level first commitment** (`results/20261214-035320-mirror-lagerr-n200`, stages 1–4): −20 … +20 ms
  gave 94.5, 92.5, 91.0, 91.0, 90.0, 87.0, 86.0%; jitter 73.5%; position error 10/20 mm 92.5/90.5%.
- **The grid has no lag-error axis.** It was to be added only if ±10 ms moved pass rates by more than 5 points;
  it moves them by at most 3.

### 4. Grid, stored sets, envelope and speeds

`sweep grid --n 50 --grid-rcs 0` (`results/20261214-042349-hande-grid-flat-mirror`, 807 s), pass rate in %:

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 58* | 62* | 70 | 86 | 90* |
| 20 ms | 94* | 80 | **96*** | **98*** | **96** |
| 30 ms | 84* | 94 | **96** | **100** | **96** |
| 40 ms | 86 | 88 | **96** | **98** | **100** |
| 60 ms | 82 | **98** | **96** | **100** | **100** |
| 80 ms | 78 | 92 | **98** | **100** | 92 |
| 100 ms | 76 | 84 | **96** | **100** | **96** |
| 120 ms | 66 | 82 | 88 | 90 | 86 |

Bold: ≥ 95%. \*: a candidate set beat the shared default (every time, the +30 ms commit delay; by 4–16 points).

- **R15 is not met in every cell, but the likely lab region passes:** lag 20–100 ms with e_n 0.85–0.92 gives
  17 of 18 cells at ≥ 95% (mean 97.4%). The failing regions:

  | Region | Mean | Failures |
  |---|---|---|
  | e_n 0.75 (lag 20–100 ms) | 83% | runaway 30, walk-off 17 in 300 runs |
  | e_n 0.80 (lag 20–100 ms) | 89% | walk-off 14, runaway 13 in 300 |
  | lag 10 ms | 73% | off-band 22, runaway 20, dead ball 6, apex low 6 in 250; the clamp acts in all 250 |
  | lag 120 ms | 82% | walk-off 30, runaway 14 in 250 |

  By e_n: 0.75 78%, 0.80 85%, 0.85 92%, 0.90 96.5%, 0.92 94.5%. Over all 2000 runs: runaway 84, walk-off 77,
  off-band 27, dead ball 10, apex high 6, period doubling 6, apex low 6. At low e_n the ball needs a firmer hit
  every bounce, and the runaways say the energy loop overshoots there; its gain and α limits aren't among the
  searched parameters yet.
- **Stored sets.** One file per cell in `params/` (40 flat cells), searched over commit delay +30 ms and tilt
  limit 4° or 8°. The rhythm's stroke and timing-band parameters don't apply to the mirror and aren't stored.
  `sweep lookup --lag 0.045 --en 0.83 --rc 0` returns the 40 ms / 0.85 cell (96%); add `--strategy rhythm` for the
  rhythm's sets.
- **Envelope (R16)** over the mirror's travel and the trims, worst over the 2000 grid runs: elbow 33.5°, wrist 2
  43.5°, reach 0.24 m, inner cylinder 0.19 m, ball column 7.2 cm. No violation.
- **Speeds.** Nominal drop set: peak TCP speed per run median 0.45 m/s, p90 0.60; passing runs stay at or below
  0.97 m/s; the 3 runs above 1 m/s all had the clamp acting. Peak TCP acceleration per run median 19.5 m/s², p90
  62 (tick to tick). The nominal single run peaks at 0.44 m/s with no clamp. Over the grid the worst run reaches
  3.48 m/s, in the clamp, and runs with clamps rise from 38–47 of 250 per lag at 60–120 ms to 250 of 250 at
  10 ms.
- **A 250 mm/s TCP limit would bite in nearly every run:** 1995 of 2000 grid runs exceed it, for a median 3% of
  the run (2.5–7% by lag), and up to 56% in a cell's worst 10% of runs. The mirror itself needs only
  α·v_in ≈ 0.22 m/s at impact; the excess comes from the follow and tilt moves on top. If the lab limit is that
  low, those trims need a speed cap.
- **Grip load.** Peak moment on the grip over the nominal set: median 0.36 N·m, worst 1.12. Worst grid run
  2.57 N·m (lag 80 ms, e_n 0.85, clamp acting), above the fingers' 2.00 N·m about Z; the next worst is 1.89 N·m.

### 5. Face tilt and sensitivity

- **Face tilt** (`results/20261214-042846-hande-face-tilt-mirror`, 200 drops per row, each drop's TCP tilt bias
  scaled to the limit): 0° 99.0%, 0.25° 98.5%, 0.5° 99.0%, 1° 98.5%. Threshold **at least 1° per axis**, the
  largest value tested; nothing above 1° was tried. With the rhythm it was 0.5°, and 1° cost 6 points.
- **Sensitivity** (`results/20261214-042959-hande-sensitivity-mirror`, 200 drops): 197/200, so 3 failures to
  split. No factor stands out: the largest difference between a factor's low and high third is 4 points (dead-time
  share, camera latency). Release phase, the rhythm's largest factor, doesn't apply to the mirror and is skipped.

### 6. Single run and viewer

- `sim.run --headless` (`results/20261214-043010-mirror-nominal`): passes, 22 bounces in 10 s, apex over the last
  3 s 0.247–0.253 m, α median 0.098, paddle at 1.02 times the intended speed at impact, peak TCP 0.44 m/s, no
  clamp.
- `mjpython -m sim.run --view` opened the passive viewer and replayed the run; the window was still open after
  12 s, when I closed it. I didn't look at the window. Instead, frames from the same run rendered offscreen
  (`results/20261214-043134-mirror-nominal-video`, `video.mp4`, 4.0–4.5 s) show the ball rising over the
  gripper-held paddle and coming back down onto it. The paddle's 2.5 cm of travel is too small to see at that
  scale.

### 7. Code added in this pass

- `mirror.py`: the law, its gaps, the turn at contact and the eased start.
- `config.py`: `MirrorConfig`, `RunConfig.strategy` (configs saved before the mirror load as the rhythm), the
  strategy's default stages (mirror 1–4, rhythm 1–5) and `level_first`.
- `controller.py`: the vertical motion comes from the mirror or the stroke; stage 5 is refused on the mirror;
  the level first commitment.
- `world.py`: runs either strategy; mirror summaries add α, the impact-speed ratio and the paddle's motion near
  contacts.
- `scene.py`, `sweep.py`: time above 250 mm/s; every envelope margin in each study's summary; candidate sets and
  stored-set folders per strategy; `sweep lagerr`.
- Tests: 105 (104 pass, plus the one expected failure above). `r8_real.py` (next section) adds 3, the live
  pipeline 8: 116 in all (115 pass).
- **Code review (2026-12-14, after the pass):** correctness, testing and maintainability reviewers, findings
  checked by an independent validator; verdict "ready with fixes", no blocking finding. Fixed:
  - `sweep band` and `sweep release` time the drop to the rhythm's stroke; on the mirror default they ran every
    drop and then crashed while printing. They now stop at once unless `--strategy rhythm` is given.
  - `sweep tolerance`'s time-error rows did nothing on the mirror (only the rhythm's timing trim reads the
    committed impact time), so the mirror gets only the position rows. Its timing tolerance is `sweep lagerr`'s.
  - Mirror configs saved before the eased first fall (`results/20261214-031929-mirror-dropset-n200-stage1`)
    loaded with the ease on; they now load as they ran.
  - The controller needs its stages and `level_first` given (a default of None was a latent crash).
  - New tests for the mirror's paths while the camera can't see the ball: a bounce hidden end to end (the chain
    of predicted rebounds), a hidden low bounce followed by a seen flight (the gap rule, the takeover and its
    blend), a rebound too slow to leave (ball at rest) and the lag error's look-ahead. Each was checked by
    breaking the line it guards.

## Real flights through the mirror's predictor (2026-12-14)

**Question (plan R8, "on more takes"):** the mirror runs on the current flight's fixed-g fit. Does that fit predict
real flights, recorded by the live tracker, as well as it predicts the sim's camera model? The sim's 98.5% already
includes the errors its camera model makes, so if the real errors are about the same, it carries over.

**Method** (`r8_real.py`, reads `runs/` only): every flight of the 22 tracked takes (`runs/*track3d*`), with
`spike/events.py` run afresh: 995 flights from 16 takes (the other 6 have no flight that ends on an impact),
median flight 370 ms, apex 18.7 cm. For each flight the frames from its free-flight start (the apex event's
`release`, after any carry by the hand) are fitted as the mirror does, using only the frames up to a cut-off
before the contact, and the predicted contact (time and xy) is compared with the whole arc's free-g fit (Rapp's
ground truth, without the frames at the contact). Each real flight also gets a sim twin: the sim ball launched
from the same release state, seen through the sim camera model, against its own exact crossing. The cut-off is
how long before the contact the paddle's motion is committed: 84 ms is the hidden half-window, the nominal case
(40 ms lag + 25 ms latency is less); 60 and 120 ms bracket it.

**Result** (`results/20261214-052117-r8-real-vs-sim`; time error = predicted minus true, negative = early):

| Cut-off | Source | Time error, median [p10, p90] | Inside −10…+20 ms | Position, median / p90 | Within 20 mm |
|---|---|---|---|---|---|
| 84 ms | real | −4.3 [−8.3, −0.4] ms | 97.8% | 1.3 / 2.6 mm | 99.8% |
| 84 ms | real, hidden 84 ms after contact as in the sim | −3.5 [−7.3, −0.5] ms | 99.5% | 0.8 / 2.1 mm | 99.9% |
| 84 ms | sim twin | −1.1 [−2.0, +1.2] ms | 100% | 1.0 / 2.2 mm | 100% |
| 120 ms | real | −5.2 [−9.6, −0.9] ms | 92.8% | 2.1 / 3.9 mm | 99.8% |
| 60 ms | real | −3.6 [−7.2, −0.4] ms | 99.7% | 0.9 / 1.9 mm | 99.9% |

The window is the lag-error study's (`results/20261214-040914-mirror-lagerr-n200-levelfirst`): a prediction early
by x acts like an assumed lag x too long, and the nominal drop set stays within 5 points from 20 ms short to 10 ms
long.

**Reading:**
- **Position: as good as the sim assumes** (about 1–2 mm). The real tracker is not the limit there.
- **Time: the real fit calls the contact about 4 ms early, against 1 ms for the sim's camera,** with about twice
  the spread. The cause is in the arcs themselves: the real whole-arc fits come out with g = 9.45 m/s² (median;
  p10 9.13, p90 9.77) where the sim's drag gives 9.78, and a fit that assumes 9.81 then brings the ball down early.
  The acceleration points along −z within 0.7–1.6°, so the desk frame isn't tilted; the open tracker issue "the
  frame alias warps every other arc" (plan R7/R9) is the likely cause. The calibration's own drops gave 10.15.
- **Cost on the mirror: small.** 4 ms early is like an assumed lag 4 ms too long: the lag-error study gives 98% at
  +5 ms against 98.5% at 0. Rounding Saturday's lag measurement down (plan R22) cancels it; the study passes
  200/200 at 10–20 ms short.
- **A one-number fix if it ever matters:** the same predictor with g = 9.45, the g the tracker's arcs show, is
  centred (−0.2 [−4.0, +3.7] ms at 84 ms, 100% inside; `results/20261214-052128-r8-real-vs-sim-g945`). That g
  would be measured at setup from a few tosses, like the camB delay lock. Not adopted: no run has failed on it.
- Superseded: `results/20261214-051939-r8-real-vs-sim` (its truth fit kept the frames at the contact, which
  read about 1 ms later).

## Live pipeline with the arm simulated (2026-12-14)

> **UR5e.** The runs below are the UR5e's; the UR10e re-runs are in [UR10e section 5](#5-live-pipeline-on-the-ur10e).

**What (plan R17, built at home, no arm):** the tracker's 3D points go over local UDP to a real-time 500 Hz loop
that runs the same mirror law, controller, command-path model, IK and MuJoCo arm as the sim.
- `live_send.py`: the sender. `replay` plays a recorded take in real time, re-stamped onto the current clock and
  each point sent 12 ms after its stamp (the tracker's wait for camB); `live` runs `spike/track3d.py` unchanged
  with its tracker class swapped for one that also sends every accepted point.
- `live.py`: the runner, in two modes.
  - **ghost:** the sim paddle answers the real ball. Afterwards each fall is scored where it crossed the contact
    height: when the paddle passed z_nom rising minus when the ball crossed, the paddle speed over α times the
    ball's, and the sideways offset.
  - **handoff:** once a fall that lands within reach has 6 frames, a sim ball takes over from its fitted state and
    the sim camera feeds the controller. That tests whether a real drop's start gives a run that bounces on.
- Desk to robot frame is a shift only: `--face-desk` (or the take's median impact) goes to the face centre. The
  real desk-to-robot transform is measured in the lab (plan R19).

**Runs** (real time on this MacBook, both processes on it; the replay is the 58 s hand-paddle take
`runs/20261213-191657-track3d-paddle-taped`, 6426 points, 122 contacts):

| Run | Ticks | Ticks late > 2 ms | Worst lateness | Compute per tick p50 / p99 | Read delay p50 / p99 (12 ms is the replay's) | Points lost |
|---|---|---|---|---|---|---|
| ghost, `results/20261214-053726-live-ghost-replay-taped` | 32000 | 27 | 13 ms | 0.32 / 0.95 ms | 14.8 / 17.3 ms | 0 |
| handoff, `results/20261214-054423-live-handoff-replay-taped` | 32000 | 0 | 0.8 ms | 0.29 / 0.82 ms | 15.6 / 20.0 ms | 0 |

**Reading:**
- **The loop holds 500 Hz with room to spare.** A tick computes in 0.3 ms, 15% of its 2 ms. The late ticks
  come in bursts of 10–35 ms that recur every ~7 s in some runs and not in others. Their cause is outside the code:
  the same replay run flat out (no sleeping) shows no repeatable spike, garbage collection made no pause over 1 ms,
  and the laptop was carrying the user's camera session (load 5–20). A first run scored each finished episode
  inside the loop and stalled up to 205 ms (`results/20261214-053353-live-ghost-replay-taped`, superseded);
  scoring now runs after the loop. The plan's check is on the Windows laptop with the cameras running.
- **Ghost: where the real contact was at the contact height, the paddle's timing error is the prediction's.** On
  21 of the 25 falls whose real contact was within 20 mm of the contact height, paddle timing plus prediction
  error is within ±1 ms. The loop, command path and arm add nothing; what is left is the fixed-g predictor's
  early call (median 4.9 ms early here, 4.3 ms in the R8 study above). The other 4 met the paddle moving down.

  | Falls (ghost run above) | Scored | Paddle timing median [p10, p90] | Within ±10 ms | Speed ratio | Prediction early by |
  |---|---|---|---|---|---|
  | all | 99 of 107 | −7.0 [−33, +28] ms | 51% | 0.98 | 5.6 ms |
  | real contact within 20 mm of the contact height | 25 of 26 | −4.0 [−12, +10] ms | 56% | 1.00 | 4.9 ms |

- **A hand paddle is a poor stand-in for the arm's paddle.** The take's real contacts spread over sd 5.9 cm in
  height (p10 3 cm, p90 18 cm). The mirror fits frames from both sides of a contact that isn't at its contact
  height as one flight, and that fit is wrong. For the live ghost at home, drop the ball onto a fixed surface (the
  board), whose contact height doesn't move.
- **Real data steps the command, and the command path saturates.** On the sim's own camera the command moves at
  most 1.9 mm per tick. On the replay, refits of the current flight on a new frame move it up to 15.6 mm in one
  tick, and the first fit of a track that starts mid-flight up to 30 mm. The eased first fall only applies to a
  ball dropped from rest. The command path's clamps then act on 9464 of ~29,600 ticks. Once saturated, the
  model's clamp oscillates by itself: it closes the whole gap every tick with only an acceleration limit, so it
  can't brake. Wrist 1 swung 0.30 rad at the 3.14 rad/s cap around a target moving 0.11 rad, and the TCP
  peaked at 2.2–2.8 m/s. That oscillation is an artefact of the model (`qdd_max` is a placeholder). The steps
  are not.
- **A measured candidate fix, not adopted:** blend each refit's change in over the mirror's 50 ms `blend`, as
  takeovers already are. In `Mirror.update`, replace `self.flight = self.fit(self.frames)` under `if grew:` with
  `z_old = self.z(t)`, the refit, then `self.blend = (t, z_old - self.z_raw(t))`. Measured in a scratch copy:

  | | Clamp ticks on the replay | Peak TCP speed, replay | Ghost timing p10–p90 (all / clean) | Sim nominal drop set (n = 200) | Its peak TCP speed |
  |---|---|---|---|---|---|
  | as is | 9464 | 2.63 m/s | −62…+20 / −36…0 ms | 98.5% | 2.04 m/s |
  | refits blended | 820 | 1.26 m/s | −29…−2 / −15…−2 ms | 98.5% | 1.58 m/s |

  (Offline replay, faster than real time; the as-is row is the same code as the real-time run.) Adopting it changes
  every mirror result, so it waits for the user. Add the predictor's g from the tracker (R8: 9.45) and the
  remaining few ms early would centre too.
- **Handoff: a drop-like fall bounces on, a thrown one walks off.** Three handoffs in the run above. The one fall
  released like a drop (29 cm up, 0.26 m/s sideways) bounced 22 times in 10 s, apexes 21–25 cm, a pass. Two
  hand-thrown balls (0.33 and 0.54 m/s sideways) walked off after 2 bounces: their first contact needed the
  6° tilt clamp. The sim's drop set releases balls at rest, so sideways speed at release is untested there.
  Before the reach gate, 2 of 3 handoffs fell 20 cm beside the paddle (`results/20261214-053903-live-handoff-replay-taped`,
  superseded).
- **Viewer:** `--view` works (`results/20261214-054456-live-ghost-view-smoke`), but its window stalls the loop
  ~0.2 s as it opens and each sync costs ~1 ms. Watch with it; measure timing without it.

**For the live test at home (user, cameras on):**
1. Lift a ball 20 cm in `track3d.py`'s window: z should rise 200 mm (axes and scale).
2. Start the tracker through the sender, `.venv-calib/bin/python -m sim.live_send live --label desk`, and toss
   the ball until the camB delay locks. Then start the runner,
   `.venv/bin/python -m sim.live --mode ghost --seconds 120 --label desk` (points sent before it listens are
   dropped).
3. Drop the ball from rest, about 25 cm above the board centre, onto the board; take it out of view between drops
   (a track that goes stale for 0.25 s ends an episode). Then the same with `--mode handoff`.
4. Read `summary.json`: loop lateness while the cameras run, read delay, ghost timing on the board drops (their
   contact height is fixed, so all of them are clean), handoff passes.
5. Likely first failure: hand jitter before the release starts a false first fall (4 frames 1 cm below the
   highest point). Hold the ball still, or release it from a resting point.

Ghost can't see the cameras' glass-to-stamp latency (both sides use the tracker's stamps); `--stamp-latency-ms`
takes a measured value off every stamp.

## Gripper-held standard paddle (2026-12-14)

> **UR5e.** The gripper and paddle numbers apply to both arms; the working pose, margins and results are the UR5e's.

> **History: rhythm.** The setup, gripper numbers, working pose, envelope and grip loads still apply; the
> controller results are the rhythm's. The third pass above replaces them.

**Setup (user, 2026-12-14):** the lab arm keeps its Robotiq Hand-E two-finger gripper, which holds a standard
flat ping-pong paddle with a straight handle. Nothing bolts to the flange.

**Gripper numbers** (Robotiq, *Hand-E Instruction Manual for Universal Robots*, 2024-04-02, §5.1–5.2):
- TCP (fingertip ends) 157 mm from the flange; 1.07 kg with coupling, centre of mass 59 mm out.
- Fingers 100.5–146 mm above the gripper base, 24 mm wide, closing along the gripper's X; 50 mm stroke.
- Grip force 20–185 N. A power-off brake keeps the grip without power.
- Finger limits: 139 N; moments 2.65 / 3.74 / 2.00 N·m about X / Y / Z.

The paddle sizes are typical, not measured (`scene.PADDLE`): handle 100 × 30 × 24 mm, blade 158 × 152 mm,
10 mm thick with rubber, 170 g.

**Grasp modelled** (`PhysicsConfig.mount = "hande"`, the default; `"flange"` keeps the first version):
- The gripper points along the handle, and the fingers close on the handle's two flat faces. The face normal is
  therefore the fingers' closing axis.
- The handle goes in to 5.5 mm short of the finger base, so the fingers hold its last 40 mm.
- The face centre sits 296 mm out along the tool axis (about 0.14 m beyond the fingertips), with the black side
  up.
- IK now also holds the handle's direction (`handle_heading_deg`); before, the spin about the normal was free.
- The friction-only rotation of a two-finger grip is about the closing axis. In this grasp that turns the paddle
  in its own plane, so the face stays level. Impacts and weight load the pads in compression instead.

**Working pose** (searched over 5 handle headings × 0.50–0.95 m out × 0.10–0.55 m high, 16 IK seeds each, every
pose checked over the whole stroke range):
- **Face at (0, 0.85, 0.30) m, handle pointing straight out (+y)**, so the gripper sits between the base and the
  paddle. Joint angles −107.2, −58.4, 115.8, 122.6, −72.8, −90.0°.
- Worst margins over the stroke range: elbow 34°, wrist 2 47°, reach 0.23 m, inner cylinder 0.20 m.
- New check, ball space: nothing on the arm or gripper may enter a 6 cm-radius column from 3 to 38 cm above
  the face. The nearest thing is the gripper, 7.7 cm away. No run in the drop sets or the grid got closer than 7.2 cm.
- Headings across the arm (0° / 180°) also work, with less wrist-2 margin. Diagonal headings (45°, 135°) are poor.

**One controller change, from a shown failure.** With the gripper, every face tilt about the face centre also
swings the gripper about 3 cm up or down for 6°, because the face is 0.3 m out. At the old tilt speed (100°/s)
that drove joints into the speed and acceleration clamps:
- 35/50 passed on the nominal drop set (`results/20261214-004742-hande-dropset-nominal`);
- clamps acted in 29 runs;
- shoulder lift and wrist 1 hit π rad/s.

Same 50 drops at slower tilts:

| Tilt speed (`tilt_rate_deg`) | 100 | 50 | 30 | **20** | 15 | 10 |
|---|---|---|---|---|---|---|
| Passed / 50 | 35 | 36 | 39 | **41** | 38 | 37 |
| Runs with clamps | 29 | 24 | 22 | 20 | 19 | 15 |

20°/s is now the default (a 6° tilt takes 0.3 s, inside one 451 ms period). 15–30°/s are within sampling noise
of each other. These rows came from a scratch script on the standard drop set (seed 0, 50 drops), not a result
folder. The 20°/s row is repeated in `results/20261214-005844-hande-dropset-nominal-tilt20`.

**Results with the gripper** (all at 20°/s, flat face; compare with the flange numbers):

| | Hand-E, standard paddle | Flange disc (flat) | Folder (Hand-E) |
|---|---|---|---|
| Nominal drop set (lag 40, e_n 0.85) | **41/50** (walk-off 7, dead ball 2) | 41/50 | `20261214-005844-hande-dropset-nominal-tilt20` |
| Open-loop timing band (stage 1) | −150 … +92 ms | same | `20261214-004733-hande-band-stage1-lag40` |
| Accuracy target (R8), commit at the apex | **±10 ms**, 20 mm (17 frames, 191 ms ahead) | ±10 ms, ≥ 20 mm | `20261214-010158-hande-tolerance-tilt20` |
| Grid, 8 lags × 5 e_n, 50 drops/cell | 0/40 at 95%; mean 67%, 12–84% | flat cells 72% (lags 20–80) | `20261214-010759-hande-grid-flat-n50-tilt20` |
| Same 25 cells (lag 20–80 ms) | 72.6% | 72.2% | |
| Peak TCP speed | 1.23 m/s nominal; 2.87 m/s worst grid run | 0.93 / 1.88 | |
| Envelope violations | 0 | 0 | |

- Grid pass rate by lag: 10 ms 26%, 20 ms 64%, 30 ms 70%, 40–80 ms 76%, 100 ms 75%, 120 ms 70%. By e_n:
  0.75 57%, 0.80 62%, 0.85 70%, 0.90 73%, 0.92 71%. Failures over 2000 runs: walk-off 295, dead ball 170, apex
  runaway 111, apex off-band 57, apex high 25.
- **Apex runaways and the clamp.** The runaways sit at short lags (10 ms 59, 20 ms 28, 30 ms 17, 40 ms 6, ≥ 60 ms
  1). The acceleration clamp acts in 47–50 of 50 runs per cell at 10–20 ms, and in 31 at 30 ms. The longer tool
  needs bigger shoulder and wrist accelerations for the same face motion, so the placeholder 40 rad/s² clamp
  now bites up to ~30 ms of lag, where on the flange it was mostly a 10 ms problem. **Measuring the real
  servoJ acceleration behaviour (R23) matters more now.**
- **Stored parameter sets.** The 40 flat cells in `params/` now come from this grid. `lookup ... --rc 0` returns
  them; for lag 45 ms, e_n 0.83 it returns 80%. The curved cells are left over from the flange version and don't
  apply to this paddle.

**Grip loads.**
- *Weight and stroke* (computed every tick: paddle as a 170 g point mass 0.11 m beyond the middle of the grip,
  acceleration smoothed over 10 ms). Peak moment on the grip: 0.33 N·m in a clean nominal run, 1.14 N·m worst
  over the nominal drop set, 2.15 N·m worst over the grid (at 10–30 ms lag, while the clamp acts). The finger
  limits are 2.0–3.74 N·m.
- *Ball impacts* (estimate, not simulated; the pad stiffness is a guess):
  - Each bounce gives about 0.012 N·s, 0.16 m from the middle of the grip. If the grip were rigid, a 1–2 ms
    contact would load the finger base with 1.7–3.5 N·m.
  - The rubber pads and the paddle's own inertia (~0.0034 kg·m² about the grip) take most of that. For a
    rotational stiffness of 100–1000 N·m/rad the grip sees roughly 0.3–1 N·m, and the face rings at 25–85 Hz
    by 0.06–0.2°. That dies out long before the next bounce.
  - The recoiling paddle (~0.14 kg effective at the face) lowers the effective restitution by about 0.035
    (0.85 → 0.815). That is inside the swept range, but measure e_n with the paddle held (R11).

**Grip slip** (`results/20261214-010238-hande-slip-tilt20`). Same 50 drops; the face tips a little further every
impact, always the same way, plus a random 0.02° per impact:

| Slip per bounce | 0 | 0.02° | 0.05° | 0.1° | 0.2° |
|---|---|---|---|---|---|
| Passed | 82% | 82% | 78% | 48% | 0% |
| Face tilt at the end (median) | 0 | 0.4° | 1.1° | 2.0° | 2.4° (runs end early) |

The stage-4 integral keeps up while the accumulated tilt stays under about 1°. Beyond that the ball walks off.
The open review finding about the integral having no anti-windup was suspected here. **The second pass ruled
it out:** no commitment reached the tilt clamp at any slip rate, so anti-windup would never act. **Lab rule: measure the face
tilt after grasping and again after the no-ball stroke; if it moved by more than about 0.5°, fix the grasp.**

**Sensitivity** (`results/20261214-010834-hande-sensitivity-tilt20`, 200 drops, pass 77%). Failure rate, highest
vs lowest third of each factor:
- release phase error +30 points;
- TCP tilt bias (0–1.4°) +22 (+10 on the flange);
- dead-time share +21;
- release height −19 (low drops fail more);
- everything else within ±7.

So the face tilt from the grasp now matters about twice as much as with the flange mount.

**Payload for the arm (R22):** gripper 1.07 kg with its centre of mass 59 mm out, plus paddle 0.17 kg at ~0.25 m
along the tool axis. That gives about **1.24 kg with its centre of mass ~86 mm out along the tool axis**, slightly
off-axis toward the face. Enter the measured paddle values.

**Video:** `results/20261214-005838-hande-video-pass` (nominal run, pass, 22 bounces), side view showing the gripper
and the handle.

**Still from the flange version:** the low-peak stroke comparison, the impact-law cross-check (geometry-free), and
the first ladder record. The stroke design and the camera model don't depend on the mount.

## Second pass (2026-12-14): why runs fail, two review findings, two lab numbers

> **History: rhythm.** Measured with the rhythm controller. The level first commitment and the face-tilt threshold are re-done for the mirror law in the third pass.

From the second pass of `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`, run on the MacBook on the
same Hand-E setup and defaults as the section above. **The controller is unchanged at the end of this pass:** one
review-finding fix was built, measured and reverted, and the other was ruled out by the logs before building.
So the grid, the tolerance and sensitivity studies and `params/` from the section above still stand.

### 1. Failure logs

**What was added** (logging only):
- Each run's summary counts:
  - `flights_uncommitted`: flights that ended on the paddle with no commitment made during them. They are
    counted from the true impacts, so a flight the camera never saw still counts.
  - `commit_skips`: commit attempts that returned without committing, by reason (`too few frames`, `no fit`).
  - `commits_tilt_clamped`: commitments whose tilt sat at `tilt_max_deg`.
- Each commitment record also holds its tilt (`tilt_deg`, `tilt_clamped`), and failed attempts are logged
  (`skips`).
- The drop-set study writes `failed_runs.json`: each failed run's config, summary, bounces, apexes,
  commitments and failed attempts.
- Study summaries sum the counters over all runs and over the failed runs (`commitments`).

**Logging changed nothing.** The nominal drop set re-ran at 41/50. All 50 run summaries are equal to those in
`results/20261214-005844-hande-dropset-nominal-tilt20`, apart from the new fields
(`results/20261214-013027-hande-dropset-nominal-logs`).

**200-drop baseline** (`results/20261214-013111-hande-dropset-nominal-n200-baseline`): **154/200 (77%)**:
walk-off 29, dead ball 15, apex runaway 2. The review-finding fix was judged against this, on the same drops, so
the comparison is paired run by run.

| | All 200 runs | The 46 failed runs |
|---|---|---|
| Flights that ended on the paddle | 3644 | 263 |
| ... with no commitment | 159 (4%) | 149 (57%) |
| Commit attempts that didn't commit | 1 (too few frames, in a passing run) | 0 |
| Commitments with the tilt at its 6° clamp | 0 of 3584 | 0 of 138 |

So failed runs go without a commitment for most of their flights, but never because an attempt failed and never
with the tilt clamped.

**Why a flight goes uncommitted.** I replayed the 46 failed runs with a read-only trace of the frames and events
the controller received, and every replay matched its stored run. The scripts and their outputs, including the
first-tilt numbers in group 2 below, are in `results/20261214-015906-hande-failure-analysis`. The
**deadline** below is the latest moment a commitment can still act: the impact minus the controller's lag, the
shift margin and the shortest (50 ms) phase shift. The runs had 171 uncommitted flights: 149 ended on the paddle
and 22 ended in the loss.
- **145 had no frame at all before the deadline.** These are low bounces (median flight 112 ms, median apex 2 cm)
  that the 168 ms contact window hides end to end. No commit logic can act on them.
- **15 had 1–5 frames.** That is fewer than a fit needs.
- **11 had 6 or more frames in time:**
  - In 9 of them, **neither an impact event nor an apex event arrived**. `spike/events.py` forgets everything after
    a 250 ms gap between points (`ARC_GAP`). A hidden low bounce leaves a gap of about 84 ms + its flight + 84 ms,
    so the next flight is never announced.
  - The other 2 got an impact event but no apex event. Both were the last flight before a walk-off.

**The two groups of failed runs:**

1. **First impact far off phase, then hidden low bounces** (35 of the 46: 29 late, 6 early, 62–211 ms off).
   Failures: dead ball 15, walk-off 18, apex runaway 2.
   - The first commitment sees the error. Its prediction is about 30 ms larger than the error the ball finally
     lands with (median): the difference is the shift it applied.
   - The shift it can apply is small. The first fall (median release 23 cm) leaves little time between the
     commitment and the impact. In half of these runs the commitment came less than lag + margin + 50 ms before
     the impact. Only the shortest blend then fits, and the rate cap allows exactly 31.8 ms.
   - The first bounce comes out low. The next flights are hidden (median 3 uncommitted per run), and the ball dies
     or walks off.
   - The plan named four runs in the 50-drop set (bounces/commitments 11/2, 7/2, 12/3 and 13/3). All four are this
     case:
     - first impact 101–159 ms late;
     - the first commitment predicted 122–178 ms and could shift 31.8 ms;
     - then 5–10 uncommitted flights.
2. **Quick walk-offs after an on-time first impact** (11 of the 46, all walk-offs; median 1.36 s and 2 bounces).
   - A hand drop falls straight down, so the ball has no sideways speed at its first impact. Even so, over all 110
     on-time drops the first commitment tilts the face by a median 0.83° (90th percentile 1.76°). The reason is
     that the reflection law takes the sideways speed from only 4 frames, each with 1.09 mm of noise.
   - The quick walk-offs had larger first tilts (median 1.65°) and larger TCP tilt biases (median 0.96°, against
     0.73° in passing runs). They left the first impact with 0.15 m/s of sideways speed (passing runs 0.07 m/s)
     and landed 27 mm off centre (passing runs 13 mm).
   - Pass rate of on-time drops by the first commitment's tilt:

     | First tilt | < 0.5° | 0.5–1° | 1–1.5° | ≥ 1.5° |
     |---|---|---|---|---|
     | Drops | 26 | 35 | 30 | 19 |
     | Passed | 100% | 97% | 83% | 74% |

   - Two other candidate causes were ruled out. The tilt was still moving at the first impact in only 1 of the 11
     runs. The follow set point reached its 50 mm limit in only 2 of them, and only at their last impacts.

These are findings, not fixes. Each fix needs its own step, and the plainest candidates are:
- for group 2, keep the face level at the first impact after a drop (or wait for more frames before tilting),
  because a hand drop has no sideways speed to reflect;
- for group 1, time the release (section 4 below);
- for the 9 unannounced flights, a gap rule in `spike/events.py` (read-only here; that's the user's call).

### 2. Retry a failed commitment, and commit without an apex event: built, measured, reverted

**Gate: open.** 11 uncommitted flights in failed runs still had 6 or more frames before their deadline.

**Built as planned:**
- a failed attempt tries again on each new frame;
- a flight with no apex event commits once it has 6 frames after the impact and the fit shows the ball falling;
- neither commits past the deadline.

**Two corrections the paired run forced:**
1. The trigger as written ("the fit shows the ball falling") fired up to a frame before the real apex event, and
   so took over normal commitments. In run 64 it committed at 0.480 s and the apex event arrived at 0.490 s. That
   changed 6 runs, 3 each way, with no retry involved
   (`results/20261214-013914-hande-dropset-nominal-n200-retry`, 154/200 with a different failure mix). Fix: wait
   until the fitted apex is 25 ms (3 frames) behind the latest frame.
2. Giving up at the deadline also blocked an apex event that arrived afterwards, which the old code still
   commits. Two passing runs then failed (`results/20261214-014123-hande-dropset-nominal-n200-retry-wait`,
   152/200). Fix: giving up stops only the late attempts.

**Result after both corrections: 154/200, the same as the baseline**
(`results/20261214-015646-hande-dropset-nominal-n200-u11-final`, run once more from the saved
version before reverting it):
- The late paths fired in 4 runs. In 3 failed runs the late attempt was already past its deadline, so nothing
  committed. In 1 passing run a retry committed.
- Every other run is identical to the baseline, run for run.
- No flight ever committed without an apex event. The 2 flights that had an impact event but no apex event
  reached the overdue-apex condition only after their deadline.

**Reverted**, because it doesn't pass more drops; this section keeps the numbers. The flights it was meant for
are mostly the 145 that are never seen in time, and the 9 that `spike/events.py` never announces, and it can't
reach either.

### 3. Stage-4 anti-windup: skipped by its gate

**Gate: closed.** Anti-windup only acts while the tilt sits at its clamp, and no commitment in the failed runs
had a clamped tilt (0 of 24 in the 50-drop set, 0 of 138 in the 200-drop baseline).

The review note expected windup to matter for grip slip, so I re-ran the slip study with the counters
(`results/20261214-014606-hande-slip-logs`). Its pass rates match the stored study
(`results/20261214-010238-hande-slip-tilt20`): 82, 82, 78, 48 and 0%. **No commitment reached the 6° clamp at any
slip rate**, not even at 0.2° per bounce, where every run fails (0 of 568 commitments).

The commanded tilt never gets near the clamp, so windup isn't what loses those balls. An untested reading: a face
that keeps tipping is a ramp, and a pure integral follows a ramp only with a lag. The lab rule above (re-measure the
tilt after the no-ball stroke) stays the answer to slip.

### 4. Two numbers for the lab protocol: release timing and face tilt

**Why:** in the sensitivity study, release phase error (+30 points) and TCP tilt bias (+22) are the two largest
failure factors. Section 1 shows how they act: first impacts far off phase cause 35 of the 46 failures, and face
tilt feeds the quick walk-offs.

**What was added.** Two drop options, used only when a run doesn't set the release phase:
- `release_err`: the release comes this long after the on-time moment, the one that lands the ball on the
  designed impact phase. Positive means the ball is late. Tested: +50 ms makes the first impact 50 ms late.
- `cue_height`: the on-time moment is worked out for this height instead of the drop's own, like a cue timed
  for a marked height.

**Release timing** (`results/20261214-015336-hande-release-timing`). There are 200 drops per row. The rows
differ only in the release timing: each drop gets one Gaussian draw, scaled by the row's sd. "± 30 ms" means
an sd of 30 ms.

| Release | Passed | First-impact error, median | Failures |
|---|---|---|---|
| Today: any moment in the stroke | 77.0% | 46 ms | walk-off 29, dead ball 15, apex runaway 2 |
| On time for the drop's own height | **92.0%** | 1 ms | walk-off 15, apex high 1 |
| ... ± 30 ms | 90.0% | 7 ms | walk-off 16, apex runaway 2, dead ball 2 |
| ... ± 60 ms | 89.5% | 9 ms | walk-off 12, dead ball 6, apex runaway 2, apex off-band 1 |
| ... ± 100 ms | 86.0% | 16 ms | walk-off 17, apex runaway 6, dead ball 4, apex off-band 1 |
| Cue timed for 25 cm, released from 22–28 cm, on time | **96.5%** | 5 ms | walk-off 4, apex off-band 2, period doubling 1 |
| ... ± 30 ms | 93.5% | 8 ms | walk-off 11, apex runaway 2 |
| ... ± 60 ms | 90.0% | 10 ms | walk-off 15, apex off-band 3, dead ball 2 |
| ... ± 100 ms | 88.5% | 23 ms | walk-off 13, dead ball 5, apex runaway 4, apex off-band 1 |

- A timed release lifts the drop set from 77% to 86–92%, even with a sloppy ±100 ms release. That is the
  largest single gain the sim has shown.
- **Release tolerance: an sd of 60 ms** keeps the pass rate within 5 points of an on-time release (89.5% against
  92.0%). At 100 ms it is 6 points down.
- With the 25 cm cue the tolerance is an sd of 30 ms (93.5% against 96.5%; 60 ms is 6.5 points down). The cued
  rows start higher, so the same 5-point rule bites sooner.
- **The cued variant releases from 22–28 cm only, so it leaves out the low 15 cm drop.** Its 96.5% clears the 95%
  bar, but it isn't the full drop set.
- With a timed release, dead balls almost disappear (15 → 0–6), because they came from first impacts far off
  phase. What remains is mostly walk-offs, which face tilt (below) and the first-fall tilt (section 1) drive.

**Face tilt** (`results/20261214-015554-hande-face-tilt`): the same 200 drops in every row, with each drop's TCP
tilt bias scaled down to the row's limit.

| TCP tilt bias limit, per axis | 0° | 0.25° | 0.5° | 1° (today) |
|---|---|---|---|---|
| Passed | 83.0% | 82.5% | 83.0% | 77.0% |
| Walk-off | 9 | 9 | 12 | 29 |
| Dead ball | 21 | 22 | 17 | 15 |

- **Face-tilt threshold: 0.5° per axis.** Up to 0.5° the pass rate equals that of a perfectly level face. At 1°
  it loses 6 points, all of them as extra walk-offs (9 → 29).
- A level face alone reaches 83%. Most of the remaining failures are dead balls from drops far off phase, which a
  timed release removes. **The two numbers fix different failures. A run with both was not done.**
- In the sim, the bias is the face's tilt minus what the controller assumes. In the lab, the face can meet the
  limit in two ways: level the grasp, or measure the face tilt with the cameras and enter it in the TCP
  orientation. The second way is my suggestion and hasn't been tried.

**For the lab protocol:**
- drop in time with the stroke, on a cue at the right phase: a hand timed to within an sd of 60 ms keeps nearly
  all of the gain;
- after grasping, the face is within 0.5° per axis of what the controller assumes;
- the slip rule above still holds: re-measure the face after the no-ball stroke.

Whether to switch from a free drop to a timed one is your decision. It changes the lab's drop procedure ("a ball
dropped by hand onto the running stroke").

### 5. Re-run and stored parameter sets

(The rhythm's stored sets have since moved to `params/rhythm/`; `params/` now holds the mirror law's.)

Neither fix was kept, so the controller is the same as in the section above, and there is nothing to re-run:
- the flat grid (`results/20261214-010759-hande-grid-flat-n50-tilt20`) stands, and so do the 40 flat files in
  `params/`;
- the tolerance study (`results/20261214-010158-hande-tolerance-tilt20`) and the sensitivity study
  (`results/20261214-010834-hande-sensitivity-tilt20`) stand.

The release-timing and face-tilt options added for section 4 are off by default, and a run without them is
unchanged.

## How to run

All commands from the repository root. Only `pytest` was installed (into `.venv`). The mirror law is the default
strategy; add `--strategy rhythm` to any command for the rhythm baseline.

```bash
.venv/bin/python -m pytest sim/tests                    # 127 tests (one marked as an expected failure), ~90 s
.venv/bin/python -m sim.run --headless                  # one nominal run (Lite 6) -> sim/results/<stamp>-run/
.venv/bin/python -m sim.run --headless --arm ur10e      # ... on the UR10e setup (working point, Hand-E, clamps)
.venv/bin/mjpython -m sim.run --view                    # same run, played back in the MuJoCo viewer
.venv/bin/python -m sim.run --headless --video          # also renders video.mp4 (offscreen) into the result folder
.venv/bin/python -m sim.run --headless --lag 0.08 --en 0.80 --drop-height 0.15
.venv/bin/python -m sim.run --headless --lag-err -0.01  # mirror: assumed lag 10 ms shorter than the true one
.venv/bin/python -m sim.run --headless --stages 1 2 3 4 --no-level-first   # mirror options: --alpha0, --energy-gain
.venv/bin/python -m sim.run --headless --strategy rhythm --drop-phase 1.0  # the rhythm baseline
.venv/bin/python -m sim.sweep dropset --n 200           # randomized drops at nominal reality (+ failed_runs.json)
.venv/bin/python -m sim.sweep lagerr --n 200            # mirror: error in the assumed lag, jitter, position error
.venv/bin/python -m sim.r8_real [--pred-g 9.45]        # the mirror's predictor on the recorded real flights
.venv/bin/python -m sim.live --mode ghost --face-desk-from runs/<take>   # live loop (start first), then:
.venv/bin/python -m sim.live_send replay runs/<take>    # ... a recorded take in real time
.venv-calib/bin/python -m sim.live_send live            # ... the live tracker (spike/track3d.py) as the sender
.venv/bin/python -m sim.sweep grid --n 50 --grid-rcs 0  # the lag x e_n grid, flat paddle -> params/
.venv/bin/python -m sim.sweep lookup --lag 0.045 --en 0.83 --rc 0   # Saturday: pick a parameter set
.venv/bin/python -m sim.sweep lookup --lag 0.045 --en 0.83 --rc 0 --strategy rhythm   # the rhythm's sets
.venv/bin/python -m sim.sweep tilt --n 200              # how level the face must be after grasping
.venv/bin/python -m sim.sweep sensitivity --n 200       # which randomized factor shows up in failures
.venv/bin/python -m sim.sweep tolerance --n 50          # pass rate vs injected prediction error (time rows: rhythm)
.venv/bin/python -m sim.sweep search --n 30             # rank candidate shared parameter sets
.venv/bin/python -m sim.sweep slip --n 50               # grip slip: the face tips a little more every bounce
.venv/bin/python -m sim.sweep band --n 60 --stages 1 --strategy rhythm   # rhythm: open-loop timing band
.venv/bin/python -m sim.sweep release --n 200 --strategy rhythm          # rhythm: release timing
SIM_PROCS=6 .venv/bin/python -m sim.sweep ...           # worker processes (default 10)
```

Each run or study writes a new folder `sim/results/<YYYYMMDD-HHMMSS>-<label>/` (config, seed, summaries) and
never reuses one. Nothing is written into `runs/`, `calib/` or `spike/` (`spike/events.py` is imported with
bytecode writing switched off, so not even `spike/__pycache__` changes).

| File | What it is |
|---|---|
| `config.py` | Every input as dataclasses with JSON round-trip (`config.json` in each result folder) |
| `impact.py` | Analytic impact law, flat and concave (spherical cap) paddle surfaces, drag |
| `scene.py` | MuJoCo model, IK, working-pose search, envelope monitor |
| `command_path.py` | servoJ-like command path, its frequency response, and a fit to logs |
| `camera.py` | Camera model and the adapter to `spike/events.py` |
| `stroke.py` | Stroke design from apex, restitution and paddle acceleration at impact (the rhythm; the mirror law uses its numbers for α0) |
| `mirror.py` | The mirror law: the paddle's height from the ball's predicted height (default vertical motion) |
| `controller.py` | The staged controller (sideways trims, and the rhythm's timing trim) |
| `world.py` | One episode: the loop, the drop, failure labels, metrics |
| `run.py` | CLI for one run (headless or viewer) |
| `r8_real.py` | The mirror's predictor on recorded real flights against the sim camera on twin flights (plan R8) |
| `live.py` | Real-time 500 Hz loop on received ball points: ghost and handoff modes, loop timing (plan R17) |
| `live_send.py` | Sends ball points over local UDP: a take replayed in real time, or the live tracker |
| `sweep.py` | Drop sets, lag error, the grid, parameter lookup, face tilt, sensitivity, tolerance, parameter search, slip; for the rhythm also timing band and release timing |
| `params/` | Stored parameter sets, one file per grid cell: the mirror law's on the UR10e; the UR5e's in `params/ur5e/`; the rhythm's (UR5e) in `params/rhythm/` |
| `results/` | One folder per run or study |

---

## 1. Physics core: impact law and drag

**What.** `impact.collide` checks the ball against the paddle surface every physics step (0.5 ms). When the
ball touches the surface and moves toward it, its velocity relative to the paddle's contact point is replaced:
the normal part becomes −e_n times its incoming value, the tangential part e_t times. The paddle's velocity is
taken at the contact point, including its rotation. The ball is then put back on the surface. The surface is
either flat or a concave spherical cap of radius Rc (the normal at 50 mm off-centre on Rc 1 m tilts 0.05 rad
toward the centre).

**Why.** MuJoCo's soft contact can't give an exact, sweepable restitution. In the planning session, the
time-constant `solref` form gained energy (e = 4.7–35), and the direct form needs calibrating per setup.
MuJoCo also can't collide a concave mesh. The impact law makes e_n exact and independent of the time step, and
turns the concave paddle into a formula. MuJoCo still steps the free ball (gravity plus quadratic drag
F = −½ρ·Cd·A·|v|·v, Cd 0.47, ρ 1.2, applied through `xfrc_applied` as in `spike/replay_mujoco.py`).

**Checks** (`tests/test_impact.py`, all to 1e-9): 2 m/s straight down on a still flat paddle with e_n 0.85
leaves at 1.7 m/s; a paddle moving up at 0.5 m/s with the ball in at 2.4 m/s sends it out at 2.965 m/s;
a separating ball is left alone; e_t scales the tangential speed relative to the paddle; the cap's normal tilt
and the restoring direction; the config JSON round-trip.

## 2. Scene, working pose, IK, envelope

> **UR10e (2026-12-14):** the scene now loads the Menagerie UR10e with its flange at UR's d6 (116.55 mm), and the
> working pose is (0, 1.15, 0.30) m; see [UR10e: the lab arm](#ur10e-2026-12-14-the-lab-arm). This section
> describes the first version (UR5e, disc on the flange).

**What.** `scene.build_model` loads the Menagerie UR5e, puts a visual-only paddle (radius 75 mm) on the flange
with a `paddle_face` site, and adds a free ball. All contacts are off. The arm is kinematic: the world sets its
joint angles and speeds from the command-path model every physics step, so the Menagerie actuators and gravity
sag (~5 mm) play no part.

**Working pose.** `search_working_pose` tries face-up points 0.45–0.55 m in front of the base at heights
0.10–0.60 m. At each point it solves IK for the point itself and for every corner of the stroke range
(±6 cm vertical, ±5 cm sideways, ±6° tilt), then ranks the points by their worst envelope margin.
Rule limits: elbow within ±160°, wrist 2 at least 20° from 0 and ±180°, shoulder-to-flange distance under 0.85 m,
tool at least 0.30 m from the base axis. Points at r = 0.55 m tie for the best score at heights 0.10–0.35 m. I
chose the middle of that group:

| Face centre (robot frame) | Joint angles (deg) | Worst margins over the stroke range |
|---|---|---|
| (0, 0.55, 0.30) m, face up | −104.1, −39.9, 78.3, 51.6, −90.0, 14.1 | elbow 68.6°, wrist 2 64.1°, reach 0.233 m, inner cylinder 0.199 m |

This is a lab-setup input, not a measured fact: in the lab the bounce point is wherever the camera bar and
paddle end up, and the same search can be re-run for it.

**IK.** Damped least squares, iterated to convergence (1 µm, 1 µrad) every control tick, seeded from the last
solution. Converged IK adds no lag the real arm doesn't have. Spin about the face normal is left free.
Worst IK error in any run so far: under 1 µm (`ik_worst_m` in each summary).

**Envelope monitor.** Per run: peak joint speeds, peak TCP and elbow speed, peak TCP acceleration, the worst
margin of each rule, and the Jacobian's condition number.

**Checks** (`tests/test_scene.py`): pose face-up within 0.1° and on its point within 0.1 mm; 200 random IK targets
in the stroke range converge to < 0.1 mm and < 0.05°; an elbow at 165° and a point 0.20 m from the base axis are
flagged; the ball model compiles with the ball at rest.

## 3. Command-path model (servoJ-like)

**What.** Each joint target sent at 500 Hz goes through:

1. dead time Td, read from a ring buffer with linear interpolation, with ±2 ms uniform jitter per tick;
2. a critically damped second-order filter with time constant τ (no overshoot);
3. joint speed and acceleration (40 rad/s², placeholder) clamps, counted when they act. The speed clamp is per
   joint: UR10e 2π/3 rad/s (120°/s) on base and shoulder and π rad/s on the rest; the UR5e's runs used π rad/s on
   all six.

The sweep axis is the **total effective lag** L = Td + 2τ (2τ is the filter's low-frequency delay), split by a
dead-time share: Td = share·L, τ = (1 − share)·L/2. Saturday's fit may land anywhere in that split, so each drop
draws its share from 0.3–0.8. The controller only knows L and assumes a share of 0.5.

**Why.** The one direct servoJ measurement is ~34 ms (lookahead 0.03 s, gain 1200); long lookahead with low gain
gives 80–170 ms. A delay plus a smooth filter is the simplest model that has both a pure delay and a
frequency-dependent gain and phase.

`frequency_response(f)` gives gain 1/(1 + (2πfτ)²) and phase −2πf·Td − 2·atan(2πfτ). The stroke divides its
commanded amplitude by the gain. The timing trim uses the phase.

`fit_from_log(t, target_q, actual_q)` fits Td and τ to a log (filtering and delaying commute, so the target is
filtered once per candidate τ and then shifted for every candidate Td: a 2 ms grid, refined to 0.2 ms). It is
tested on synthetic logs only; using it on Saturday's `target_q`/`actual_q` is the lab plan's job.

**Checks** (`tests/test_command_path.py`): a step waits out 30 ms of dead time, then rises monotonically with no
overshoot; a 2.2 Hz sinusoid matches `frequency_response` within 1% gain and 1° phase at three lag/share
settings; a jump beyond the speed limit is rate-limited and counted; a 50 ms log is fitted to 50 ± 2 ms (two
shares), and to ±5 ms with 0.1 mrad noise.

**Known limit.** The clamp is a plain rate limiter: a command far beyond the limits overshoots after it.
40 rad/s² is my placeholder (servoJ ignores its `a` and `v` arguments, and UR publishes no joint
acceleration limit; `ARM.md` §7.2). Clamps act in some drop-set runs at small τ; see the stage-5 notes.

## 4. Camera model and events

**What.** Every frame of the simulated camera:

- is exposed every 1/120 s; 4% of frames are missing;
- is stamped with ±1 ms uniform jitter, and during alias stretches (20% of the time, mean 0.5 s long) one frame
  period late, like the tracker's one-frame stamp alias;
- is hidden while the ball is near the paddle: from 84 ms before each contact (the ball's ballistic time to
  reach the paddle) to 84 ms after it, a 168 ms window;
- gets Gaussian noise, 1.09 mm per axis (a drop set scales it by 0.7–1.5);
- is turned into a desk-like frame (z up) through the true camera-to-robot transform, which differs from the
  nominal one by the calibration error (a drop set draws ±5 mm per axis and up to 0.5° about a random axis);
- becomes available to the controller after the glass-to-glass latency (25 ms nominal, 10–40 ms in a drop set).

Available frames go in order into `spike/events.py` `BounceEvents`, imported from `spike/` and not copied, so the
sim runs the same event timing (impact events ~130 ms after contact with the 168 ms window, apex events just
after the apex) that will run on the weekend. Events and frames reach the controller in the robot frame through
the nominal transform, so the calibration error is a real position error.

**Where the defaults come from** (`camera.frame_stats_from_take`, read-only, on
`runs/20261213-191657-track3d-paddle-taped`, 6662 frames, 119 rising arcs):

| Statistic | Taped take | Used |
|---|---|---|
| Frame interval | 8.02 ms median | 1/120 s |
| Late frames (interval > 1.5 periods) | 4.5% | 4% (plan; origin's 47-take figure is 4.1%) |
| Interval jitter (sd, normal frames) | 0.67 ms | ±1 ms uniform stamp jitter |
| Frames needing the tracker's ±1-frame alias | 22% | one-frame-late stretches 20% of the time |
| Rising-arc fit rms (median) | 1.02 mm | — |
| Per-axis noise σ = rms·√(n/(n−3)) | 1.09 mm | 1.09 mm |
| Racket-hidden contacts (origin, `anipose-setup.md`) | 104–168 ms | 168 ms window |

The plan quoted 0.7–0.8 mm for `rms_m`. On this take the median is 1.02 mm, and I used the value derived here.

**Assumption.** Frame stamps don't include the latency: the tracker is assumed to subtract a glass-to-glass
latency measured by R2. Latency only delays when a frame is available.

**Checks** (`tests/test_camera.py`): a clean camera gives one impact and one apex event per bounce, impacts within
2 ms of the truth; with 25 ms latency nothing arrives early; a 5 mm calibration offset moves event positions by
5 mm; a ±20 ms dropout and the default 168 ms dropout still give impact and apex events for every bounce;
the fitted noise is between 0.3 and 2 mm.

## 5. Stroke and the run loop

> **History: rhythm.** The stroke is the rhythm's vertical motion; the mirror law replaces it (third pass). The run loop, drop and failure labels still apply.

**Stroke design** (`stroke.design`). For steady bouncing at apex H with restitution e:

- the ball leaves at v_out, which reaches H with drag (found by integrating the vertical flight), and comes back
  at v_in (a little less than v_out with drag);
- the paddle moves up at impact at u = (v_out − e·v_in)/(1 + e) (no drag: v(1 − e)/(1 + e));
- the period is the flight time;
- the paddle height follows A·sin(phase); at the impact phase θ it moves up at u and accelerates at a_impact.
  Solving gives A and θ.

a_impact = −g/2 sits in the middle of the stability window −2g(1 + e²)/(1 + e)² < a < 0 (Holmes 1982; Ronsse &
Sternad 2010), where timing errors shrink by about e per bounce. The commanded amplitude is A divided by the
command path's gain; the phase lag is not compensated, because the ball locks to the paddle's actual motion.

| e_n | f | T | A | u at impact | v_out / v_in | θ | peak speed | peak accel |
|---|---|---|---|---|---|---|---|---|
| 0.75 | 2.215 Hz | 451.5 ms | 35.8 mm | 0.353 m/s | 2.252 / 2.179 m/s | 0.785 rad | 0.499 m/s | 6.94 m/s² |
| 0.85 | 2.215 Hz | 451.5 ms | 29.7 mm | 0.216 m/s | 2.252 / 2.179 m/s | 1.021 rad | 0.413 m/s | 5.75 m/s² |
| 0.92 | 2.215 Hz | 451.5 ms | 27.0 mm | 0.129 m/s | 2.252 / 2.179 m/s | 1.221 rad | 0.375 m/s | 5.22 m/s² |

(Apex 0.25 m, a_impact −g/2, Cd 0.47.)

**Run loop** (`world.run_episode`). The stroke ramps up over 0.5 s and runs at least 1 s before the drop. The
ball is held at the release point, then let go. Per control tick (500 Hz): camera frames and events → controller →
paddle target pose → IK → command path → actual joint angles and speeds. Per physics step (0.5 ms): arm set
kinematically (extrapolated inside the tick with the joint speeds) → impact law → drag → MuJoCo steps the ball →
camera exposes a frame when due. A run stops at 10 s of bouncing or on a loss, with a failure label:

| Label | Meaning |
|---|---|
| missed paddle | fell past the paddle without being hit |
| walk-off | left the paddle sideways after one or more bounces |
| dead ball | apex under 2 cm three times running, or chattering on the paddle |
| apex runaway | an apex over 60 cm |
| period doubling / apex low / apex high / apex off-band | survived, but the apex of the last 3 s left 20–30 cm |

A run **passes** when it survives 10 s with every apex of the last 3 s inside 20–30 cm. One run takes about
1.3 s of wall time.

**Checks** (`tests/test_stroke.py`, `tests/test_world.py`):

- Stroke design at apex 0.25 m, e 0.85, a −4.9: period 451 ± 1 ms, paddle speed and acceleration at θ within 1%
  and 0.05 m/s².
- Still flat paddle, no drag, drop from 0.30 m: first rebound apex 0.85² × 0.30 within 1 mm. With drag the
  rebound is lower, and the first impact time matches a reference integration within 1 ms.
- Designed drop, no lag, perfect camera: 10 s, every apex of the last 3 s within 1 cm of 25 cm.
- A drop 10 cm beyond the paddle edge is a missed paddle. Two runs with the same seed give identical summaries,
  and each run gets a new folder.
- **Flight vs reality.** Launching the sim ball at each recorded release of the taped take and comparing
  100–200 ms later: median 3D error under 5 mm (the test). At exactly 200 ms the median is 5.5 mm, almost all
  vertical: the sim ball sits ~5 mm low. `spike/replay_mujoco.py --headless` on the same take shows the same gap
  (−3.5 mm at 100–200 ms, −9.2 mm at 200–300 ms). The plan's "1.6 mm" came from a different measurement and
  isn't reproduced on this take. Likely causes: Cd 0.47 is too high for this ball, or the desk frame's z axis is
  slightly off vertical. The R11 drag measurement should settle it; the sweep randomizes Cd ±20% meanwhile.

**R12 timing band** (`results/20261213-234804-band-stage1-lag40`: open-loop stroke only, lag 40 ms, e 0.85,
flat, 25 cm drop at 60 phases spread over one stroke period). A first impact between **−150 ms and +92 ms** of
the designed phase settles back to 25 cm and passes (242 ms of the 452 ms period, 54% of random phases).
Outside the band every run is a dead ball within 1.5–3.5 s. This matches the planning session's 1-D estimate
(50–68% capture at −g/2) and confirms the expected first failure: the open-loop stroke can't catch a
random-phase drop.

Stroke envelope at the nominal run (no lag, perfect camera): peak TCP 0.413 m/s, 5.96 m/s², elbow 0.26 m/s,
no clamps, worst margins elbow 81.6°, wrist 2 70.0°, reach 0.293 m, inner cylinder 0.250 m.

## 6. The staged controller and its ladder record

> **History: rhythm.** This ladder was run on the stroke. Stages 2–4 carry over to the mirror law; its own ladder is in the third pass, section 2.

**One commitment per bounce.** Trims are computed once, at a commit point `commit_delay` after the apex event
arrives, and held until the next one. The very first fall after a drop gets its own commit point: 4 frames of
the ball 1 cm below where it was held. The prediction behind each commitment is a parabola through the current
flight's frames, with g fixed at 9.81 and x, y straight lines (the `spike/r8_predict.py` "fixed" model, the one
R8 measured). It gives the time the ball centre comes down to the paddle's impact height, where, and how fast.

**Stages** (`controller.py`):

1. Open-loop stroke (always on).
2. Follow sideways: the horizontal set point moves to the predicted impact point (limit ±5 cm) with a smooth
   cosine move, mean speed at most 0.25 m/s.
3. Reflection-law tilt: normal along normalize(v_out − v_in) with v_out straight up at the designed launch
   speed, clamped to ±6°, changed with a cosine move at 100°/s mean.
4. Integral term on impact-position error, added to the tilt (gain 0.3 rad/m). The error is each impact's
   position minus the previous impact's: the drift per bounce, `dxy` in the impact event. See *Decisions*.
5. Timing trim with per-bounce fallback: the predicted impact time becomes the phase the paddle will be at
   (through the controller's command-path model). An error within ±30 ms is trimmed by 30% per bounce.
   Outside it, that bounce's stroke is timed from the prediction (the whole error is shifted out), including the
   first impact after a drop. The shift is a cosine blend that ends 20 ms plus one lag before the impact. Its
   peak phase rate is capped at the stroke's own (paddle at most about 2× its normal speed); what doesn't fit
   carries to the next bounce.

Every stage can be switched (`--stages 1 2 3 4 5`). With only stage 1, the output equals the open-loop stroke
exactly (tested).

**Ladder record.** Each stage was added only after the drop set at nominal reality failed with a mode that stage
addresses. Drop set: 50 drops at lag 40 ms, e_n 0.85, flat paddle, seed 0, everything else randomized as in the
sweep (below). All stages were built; none was skipped.

| Stages | Pass | Failure modes | Dominant mode → next stage | Result folder |
|---|---|---|---|---|
| 1 | 0/50 | walk-off 43, dead ball 7 | lateral → stage 2 | `20261213-234848-dropset-stage1` |
| 1–2 | 0/50 | walk-off 42, dead ball 8 | lateral → stage 3 | `20261213-234936-dropset-stage12` |
| 1–3 | 0/50 | walk-off 33, dead ball 17 | lateral → stage 4 | `20261213-235107-dropset-stage123` |
| 1–4 | 28/50 | dead ball 19, walk-off 3 | vertical/phase → stage 5 | `20261213-235230-dropset-stage1234` |
| 1–5 | 31/50 | apex runaway 13, walk-off 2, apex off-band 2, dead ball 1, apex high 1 | phase shifts too fast → limit them | `20261213-235305-dropset-stage12345` |
| 1–5, shift rate capped at 0.5× | 32/50 | dead ball 13, walk-off 5 | first-impact correction too small → loosen | `20261213-235330-dropset-stage12345` |
| **1–5, cap 1×, first commit after 4 frames** | **40/50** | walk-off 7, dead ball 3 | ladder exhausted below 95% | `20261213-235507-dropset-stage12345-v2` |

What each step showed:

- **Stage 1.** Walk-off within ~1.5 s: a 1° TCP tilt error adds ~7 cm/s of sideways speed per bounce, and
  30 mm drop offsets plus e_t < 1 do the rest. The 7 dead balls are the random-phase capture failures the timing
  band predicts.
- **Stage 2.** Predictions landed within ~10 mm, and the paddle followed. But the ball's sideways speed kept
  growing until it reached the 5 cm follow limit. Following alone can't remove a speed.
- **Stage 3.** Fewer walk-offs (33). The mirror law cancels the incoming sideways speed, but a constant TCP or
  mount tilt error adds it back every bounce, so the ball still walks at constant speed. Two implementation fixes
  came here, not new stages: tilt and follow changes were first applied as steps, which made the arm hit its
  acceleration clamp; both now use smooth cosine moves. (The first runs also showed a start-up jump from the tilt
  bias; the arm now starts at rest on its first target.)
- **Stage 4.** The drift integral removed the walk: 28/50 passed, 3 walk-offs. Now the dead ball dominates:
  drops at a bad stroke phase.
- **Stage 5.** Timing from the prediction lifted capture, but large shifts in a short window drove the paddle at
  up to 2.0 m/s and launched the ball too high (13 apex runaways). Capping the phase rate at 0.5× the stroke's
  removed those but left the first-impact correction too small: the first commit came ~0.1 s after the release,
  with only 50–80 ms left. The cap went to 1× (paddle peak 0.88 m/s over the drop set), the end margin to 20 ms,
  and the first-fall commit to 4 frames: 40/50.

**Remaining failures at nominal reality (10/50).** Mostly low first bounces (apex 5–15 cm) after a first impact
that still lands 100–200 ms off phase. The next flights are short, and the 168 ms contact window hides most of
them, so no apex event arrives, nothing is committed, and the ball dies or walks off. The 95% gate (KTD8's
"freeze stage") is **not met** at nominal reality with these five stages. Per the plan, this is recorded as unmet
and the sweep continues with stages 1–5.

**Envelope over the 40/50 drop set:** peak TCP 0.88 m/s, peak elbow 0.76 m/s, no envelope violation, clamps in
23/50 runs. The peak TCP acceleration reported (149 m/s²) is a tick-to-tick difference that includes the ±2 ms
dead-time jitter at small τ; the stroke itself needs 5.75 m/s².

**Checks** (`tests/test_controller.py`): stage 3 tilts toward −x by atan(0.1/(2.2 + v_out)) ± 0.01° and clamps
at 6°; the prediction recovers an exact parabola; AE1: a ball 60 ms late triggers the fallback, after which the
paddle reaches its impact phase at the predicted impact, and the next in-band error is only trimmed by 30%;
trims change only on ticks with a new commitment; with only stage 1 the output is the open-loop stroke; stage 4
takes a constant drift of > 3 mm per bounce (a 0.15° TCP tilt error) to < 1 mm.

## Prediction-error tolerance (the tracking gate)

> **History: rhythm.** Measured on the rhythm. The mirror law's timing and position gates are in the third pass, section 3.

`results/20261213-235848-tolerance`: the same 50 drops at nominal reality, stages 1–5, with each commitment's
predicted impact time off by ±dt (random sign) or its position off by dx (random direction). Tolerance =
the largest error whose pass rate stays within 5 points of the same drops without error.

| Commit point | Frames seen | Lead before impact | Pass, no error | ±5 ms | ±10 ms | ±20 ms | ±40 ms | dx 5 / 10 / 20 mm | Time tolerance | Position tolerance |
|---|---|---|---|---|---|---|---|---|---|---|
| apex event | 17 | 195 ms | 0.80 | 0.78 | 0.78 | 0.24 | 0.00 | 0.72 / 0.74 / 0.78 | **±10 ms** | ≥ 20 mm |
| apex + 40 ms | 21 | 154 ms | 0.72 | 0.74 | 0.78 | 0.36 | 0.02 | 0.68 / 0.74 / 0.62 | ±10 ms | 10 mm |
| apex + 80 ms | 26 | 114 ms | 0.58 | 0.60 | 0.58 | 0.54 | 0.10 | 0.60 / 0.58 / 0.56 | ±20 ms | ≥ 20 mm |

Reading:

- **Impact-time error is what matters.** The controller tolerates ±10 ms at the default commit point; ±20 ms
  drops the pass rate from 80% to 24%. Position error up to 20 mm makes no clear difference, because the follow
  stage and the 75 mm paddle absorb it (differences of ±6 points are within the sampling noise of 50 drops).
- **Committing later doesn't help.** More frames give a better prediction, but less time remains to act on
  it, and the baseline pass rate falls (0.80 → 0.58).
- **Against R8.** The measured fixed-g predictor plateaus ~8 ms late on the impact time (origin R8 notes). That's
  inside ±10 ms but close to it. The sim's own predictor already runs on drag-affected sim flights, so that
  lateness is in the baseline here. The gate for R8: **impact-time error within ±10 ms (better: ±5 ms) at ~17
  frames / ~200 ms before impact; impact-position error within 10–20 mm.**

## 7. Sweep and stored parameter sets

> **History: rhythm.** These grids and parameter sets are the rhythm's (now in `params/rhythm/`). The mirror law's grid and sets are in the third pass, section 4.

**What.** `sweep.study_grid` runs every cell of lag {10, 20, 30, 40, 60, 80, 100, 120} ms × e_n
{0.75, 0.80, 0.85, 0.90, 0.92} × paddle {flat, Rc 2.0, 1.0, 0.6 m} (160 cells). Each cell gets a set of
randomized hand drops (`sweep.drop_set`, seeded per cell):

- release point within 30 mm of the paddle centre;
- release height 15–45 cm above the face, stratified so every set has a third of its drops below the 25 cm apex
  (low-energy drops);
- stroke phase at release uniform over the period;
- dead-time share 0.3–0.8 of the cell's lag;
- e_t 0.6–1.0, Cd ±20%, camera latency 10–40 ms, noise ×0.7–1.5, calibration ±5 mm / up to 0.5°, TCP tilt bias
  up to ±1° per axis.

A run passes per section 5. A cell passes at ≥ 95% of its drops.

**Shared parameter set.** `sweep.study_search` ran the defaults and seven variants (moving at most one of the
four searchable parameters: a_impact −3 / −7, commit delay +30 ms, tilt cap 4° / 8°, timing band 15 / 60 ms) on
the same 30 drops in four cells spread over the grid (`results/20261214-000054-search`). They differ by at most
6 points (0.63–0.69 mean pass rate), within the sampling noise of 30 drops. **The defaults are the shared set.**
The per-cell search (`--search-n`) is built, but was not run on the grid: that search showed it doesn't move
pass rates, and the time went to the studies below. Every cell's file in `sim/params/` therefore holds the
shared set.

**Grid result** (`results/20261214-001409-grid-n20`, 20 drops per cell, 3200 runs, 6 min). Pass rate in %,
**bold** = cell passes:

**Flat** (mean 65%)

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 25 | 25 | 20 | 30 | 20 |
| 20 ms | 50 | 55 | 60 | 65 | 60 |
| 30 ms | 70 | 80 | 75 | 85 | **95** |
| 40 ms | 65 | 85 | 65 | 60 | 80 |
| 60 ms | 55 | 60 | 85 | 80 | 75 |
| 80 ms | 65 | 75 | 85 | 70 | 70 |
| 100 ms | 65 | 75 | 80 | 90 | 55 |
| 120 ms | 65 | 70 | 55 | 80 | 85 |

**Rc 2.0 m** (mean 76%)

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 25 | 30 | 40 | 55 | 55 |
| 20 ms | 70 | 75 | 80 | 75 | 60 |
| 30 ms | 75 | **95** | 80 | 85 | 80 |
| 40 ms | 75 | 70 | 85 | 90 | 90 |
| 60 ms | 75 | 85 | **95** | **95** | 85 |
| 80 ms | 70 | 70 | 80 | **100** | **95** |
| 100 ms | 70 | 70 | 85 | 90 | 85 |
| 120 ms | 60 | 85 | 70 | **100** | 80 |

**Rc 1.0 m** (mean 78%)

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 30 | 50 | 65 | 60 | 30 |
| 20 ms | 65 | 65 | 75 | 70 | 80 |
| 30 ms | 85 | 75 | 80 | 85 | 80 |
| 40 ms | 90 | **95** | 75 | 90 | **95** |
| 60 ms | 75 | **100** | **95** | 80 | 85 |
| 80 ms | 80 | 85 | 85 | 90 | 85 |
| 100 ms | 75 | 70 | 90 | 85 | 90 |
| 120 ms | 70 | 70 | 85 | 85 | 85 |

**Rc 0.6 m** (mean 62%)

| Lag \ e_n | 0.75 | 0.80 | 0.85 | 0.90 | 0.92 |
|---|---|---|---|---|---|
| 10 ms | 20 | 20 | 30 | 45 | 40 |
| 20 ms | 60 | 60 | 65 | 65 | 60 |
| 30 ms | 80 | 70 | 65 | 65 | 65 |
| 40 ms | 70 | 60 | 80 | 90 | 75 |
| 60 ms | 65 | 80 | 80 | 80 | 85 |
| 80 ms | 60 | 75 | 65 | 60 | 70 |
| 100 ms | 65 | 50 | 70 | 70 | 65 |
| 120 ms | 35 | 55 | 45 | 60 | 60 |

Failure modes over all 3200 runs: walk-off 421, dead ball 329, apex off-band 100, apex high 58, apex runaway 23, period doubling 19, apex low 4.

Mean pass rate by lag: 10 ms 36%, 20 ms 66%, 30 ms 78%, 40 ms 79%, 60 ms 81%, 80 ms 77%, 100 ms 75%, 120 ms 70%.
Mean by e_n: 0.75 63%, 0.80 68%, 0.85 72%, 0.90 76%, 0.92 72%.
Envelope: 0 violations; peak TCP speed 2.03 m/s, peak elbow speed 1.34 m/s (worst runs); low-energy share per cell 0.30-0.35.

**R15 is not met.** 11 of 160 cells reach 95% with 20 drops, but none of them holds up with 50 drops (see
"Sweep density" in section 8: 0/75 cells at 95%, best 94%). The controller keeps 70–80% of hand drops bouncing for 10 s at 30–100 ms of lag. Named failing
regions:

- **10 ms lag (all paddles, 20–65%).** Not a timing problem: with a 10 ms total lag the filter's τ is 1–4 ms, so
  the command path passes the trims' command changes and the ±2 ms dead-time jitter almost unfiltered. The 40
  rad/s² placeholder acceleration clamp then acts in nearly every run, and its crude limiter overshoots.
  Check (50 drops at 10 ms): jitter off raises the pass rate from 32% to 66%, but the clamp still acts in 49/50
  runs; at 40 ms with jitter off, 86%. This region is limited by the command-path model's clamp and jitter,
  which are placeholders: Saturday's `target_q`/`actual_q` logs settle it.
- **20 ms and 120 ms (55–80%).** Same mechanism at 20 ms, weaker; at 120 ms the phase shifts have less time.
- **e_n 0.75 (63% mean).** A bigger stroke (36 mm, peak 0.50 m/s) and a less forgiving impact.
- **Everywhere:** walk-off (421 runs) and dead ball (329) dominate: the first impact after a bad-phase drop, and
  low bounces mostly hidden by the 168 ms contact window (section 6).

**Curvature (R29).** Mean pass rate: flat 65%, Rc 2.0 m 76%, Rc 1.0 m 78%, Rc 0.6 m 62%. A moderately concave
paddle (Rc 1–2 m) helps by ~12 points, and a strongly concave one (0.6 m) is worse than flat, even though it
satisfies the dossier's bound Rc > 2H = 0.5 m. **Recommendation: Rc 1.0–2.0 m. Rc 2.0 m is the flattest
within noise of the best (1.0 m) and the easiest to make.** No curvature passes everywhere.

**Parameter-set lookup.** `sweep.lookup(lag, e_n, rc)` returns the stored file of the nearest cell (distance
in grid steps: 10 ms of lag counts like 0.05 of e_n) for the built paddle's curvature, and refuses a point
outside the swept range or a curvature that wasn't swept (tested). Example for Saturday:
`.venv/bin/python -m sim.sweep lookup --lag 0.045 --en 0.83 --rc 2.0`.

**Checks** (`tests/test_sweep.py`): a two-cell, five-drop mini sweep writes its folder and one parameter file per
cell, and repeats exactly with the same seed; the lookup picks the nearest cell and refuses points out of range;
every drop set has at least 20% low-energy drops (here 30–35% per cell).

## 8. Refinement

> **History: rhythm.** Rhythm-era refinements (stroke shape, tilt rate, sweep density).

1. **Impact law vs MuJoCo contact** (`results/20261214-000933-crosscheck`, `tests/test_crosscheck.py`).
   MuJoCo direct-form contact (solref k = −1e6, b calibrated so the first bounce of a still-paddle drop from
   0.30 m gives e_n 0.85; solimp constant, a linear spring-damper; frictionless) against the impact law.
   Five bounces:

   | Step | Still flat paddle, max apex difference | Moving paddle (designed stroke) |
   |---|---|---|
   | 0.5 ms (the sim's step) | 10.1% | 4.5% |
   | 0.1 ms | **1.6%** | 2.5% |

   At 0.1 ms the two agree within the plan's 3%. At the sim's 0.5 ms step, MuJoCo's contact (~3 ms long, 6
   steps) loses restitution as the impact speed falls. That is the time-step dependence of soft contact,
   not an error in the law. On the moving paddle, where impact speeds stay near 2.2 m/s, the gap is 2.5–4.5%.
   This supports the impact law as the main model. The real ball's restitution may itself depend on impact
   speed; R11's drop tests from several heights would show it.
2. **Low-peak-speed stroke** (`--shape lowpeak`, `tests/test_stroke.py`). The paddle velocity is a flattened
   sinusoid V·tanh(k sin φ)/tanh k with V = 1.25× the impact speed. k and the impact phase are solved so speed
   and acceleration at impact match the sine design (within 1%, tested). The command pre-compensates the
   filter exactly, leaving only the dead time as lag.

   | | Sine | Low-peak |
   |---|---|---|
   | Stroke peak speed (e 0.85) | 0.41 m/s | **0.27 m/s** |
   | Stroke peak acceleration | 5.75 m/s² | 14.2 m/s² |
   | Open-loop timing band (stage 1, lag 40) | −150 … +92 ms | −81 … +29 ms (`results/20261214-002707-band-stage1-lowpeak-fixedphase-n60`)¹ |
   | Nominal drop set, stages 1–5 | 41/50 (`...-001522-dropset-nominal-final`) | 40/50 (`...-001531-dropset-nominal-lowpeak`) |
   | Peak TCP speed over the drop set | 0.93 m/s | 0.94 m/s |

   ¹ The first lowpeak band run (`20261214-001515-band-stage1-lowpeak`, −83 … +34 ms) centred its release phases on
   the sine design's phase (a bug the code review found, now fixed). The band is measured on each run's actual
   first-impact error over a whole period, so the number barely moved. In both runs one isolated failure near
   −90 ms ends the contiguous band; the passing errors otherwise reach about −185 ms (see the 50-phase run,
   `20261214-002653-band-stage1-lowpeak-fixedphase`). So the low-peak stroke tolerates late impacts less well
   than the sine (+29 vs +92 ms) and early ones about as well.

   With the full controller the low-peak stroke catches as many drops. Its own peak is under 0.3 m/s, but the
   stage-5 phase shifts and stage-2 moves still drive the paddle to ~0.9 m/s in the worst runs. So under a
   250 mm/s TCP limit, the limit would come from the trims, not the stroke. The trims' speed would need its
   own cap (stage 5's `shift_rate_max`, stage 2's `follow_speed`); not tried.
3. **Sweep density.** `results/20261214-002344-grid-dense-n50`: the likely lab region again (lag 20, 30, 40, 60,
   80 ms × all five e_n × flat, Rc 2.0, Rc 1.0), 50 drops per cell, 450 s on the laptop.
   - **0 of 75 cells reach 95%.** Best 94% (lag 40, e_n 0.90, Rc 2.0); worst 52%; mean 78%.
   - The 10 cells in this region that passed with 20 drops score 66–92% with 50. Cell-to-cell differences of
     ±10 points at n=20 are sampling noise (mean |n50 − n20| = 7 points, worst 29). Read a single cell's number
     only with 50+ drops.
   - Means by factor: lag 20 ms 67%, 30 ms 77%, 40 ms 82%, 60 ms 83%, 80 ms 83%; e_n 0.75 72%, 0.80 75%,
     0.85 82%, 0.90 83%, 0.92 79%; **flat 72%, Rc 2.0 81%, Rc 1.0 82%**. Curvature is the clearest design lever
     in this region (+9–10 points), and at 50 drops Rc 2.0 and 1.0 are tied.
   - Failures over 3750 runs: dead ball 345, walk-off 272, apex off-band 117, apex high 56, period doubling
     13, apex runaway 8, apex low 2. Envelope violations 0; peak TCP speed 1.88 m/s. At 20 ms lag the clamp
     still acts in 44–49 of 50 runs per cell.
   - These runs rewrote the stored parameter files for these 75 cells (`params/`, still the shared set); the
     other 85 cells keep their n=20 files.
4. **Sensitivity** (`results/20261214-001557-sensitivity`: 200 drops at nominal reality, pass 76%). Failure
   rate in the lowest vs highest third of each randomized factor:

   | Factor | Low third | High third | Difference |
   |---|---|---|---|
   | Dead-time share of the lag (0.3–0.8) | 15% | 43% | **+28** |
   | Release phase error (0–π) | 15% | 39% | **+24** |
   | Calibration offset (0–8.7 mm) | 22% | 33% | +10 |
   | TCP tilt bias (0–1.4°) | 19% | 30% | +10 |
   | Release height (15–45 cm) | 33% | 24% | −9 |
   | e_t (0.6–1.0) | 30% | 22% | −7 |
   | Release offset, calibration rotation, camera noise, camera latency, Cd | | | within ±4 |

   **What to measure most carefully on the weekend:**
   - the arm's command path, both its total lag *and* how much of it is pure delay (a mostly-delay servoJ, with
     little smoothing, is the worst case here);
   - the TCP/paddle tilt (mount and TCP calibration);
   - the camera-to-robot offset.

   Camera latency and noise within the swept ranges hardly matter. Release phase matters as much as anything:
   **dropping the ball in time with the stroke** (a beep at the right phase, or a release timed from the stroke)
   would remove the worst of it.
5. **Video** (`--video`, `tests/test_world.py`): `run.py --video` renders the run offscreen at 30 fps,
   1280×720, to `video.mp4` in its result folder. Examples: `results/20261214-001727-video-pass`
   (a passing nominal run, 337 frames) and `results/20261214-001737-video-fail-walkoff` (a stage-1-only run that
   walks off at 0.88 s). A mid-run frame was checked by eye: paddle, arm and ball are visible.

## Results summary

> **History: rhythm.** The first version's results (rhythm, flange disc). The current headline numbers are in the third pass's table.

| Output | Value | Source |
|---|---|---|
| Stroke (e 0.85, apex 25 cm, a_impact −g/2) | 2.215 Hz, period 451.5 ms, amplitude 29.7 mm, paddle up 0.216 m/s at impact, peak 0.41 m/s and 5.75 m/s² | section 5 |
| Open-loop timing band | first impact −150 … +92 ms of the designed phase (54% of random phases) | `20261213-234804-band-stage1-lag40` |
| Stages needed | all five: 1–3 fail by walk-off, 4 leaves dead balls, 5 gives 80–82% at nominal | section 6 |
| Nominal drop set, stages 1–5 | 41/50 (82%): walk-off 5, dead ball 3, apex off-band 1 | `20261214-001522-dropset-nominal-final` |
| Tracking gate (R8) | impact time within ±10 ms (better ±5 ms) at ~17 frames, ~195 ms before impact; position within 10–20 mm | `20261213-235848-tolerance` |
| R15 sweep | 11/160 cells at ≥95% with 20 drops, 0/75 with 50 drops (best 94%); 70–83% typical at 30–100 ms; not met | `20261214-001409-grid-n20`, `20261214-002344-grid-dense-n50` |
| Paddle curvature (R29) | Rc 1.0–2.0 m (2.0 m recommended); 0.6 m worse than flat. **Superseded 2026-12-14: the lab paddle is standard and flat** | same |
| Peak speeds (R16) | stroke 0.41 m/s; with trims up to ~0.9 m/s typical, 2.0 m/s worst case; no envelope violation in any run | sections 6–7 |
| Impact law vs MuJoCo contact | within 1.6% (still) / 2.5% (moving) at 0.1 ms | `20261214-000933-crosscheck` |

## Decisions taken while the user was away

> **History: rhythm.** Decisions from the first session (rhythm, flange disc). The third pass records its own choices in its sections.

Where the plan left something open, I took its default or the simplest reading, and logged it here:

- **Stage order.** I followed the plan's reading ("add the stage that addresses the failure"). The dominant
  failure was lateral for stages 1–3, so every stage was added in order, and **none was skipped**.
- **Stage 4's error signal.** The origin says "integral term on impact-position error … removes a constant mount
  offset … no P or D term". An integral on the absolute impact position oscillates, because with stage 3 sending
  the ball straight up, the ball's position already integrates the tilt error. I integrate the per-bounce drift
  (this impact minus the previous one, `dxy` from `spike/events.py`). A constant mount or TCP tilt produces a
  constant drift, and the integral removes it in a few bounces (tested). The ball may then settle off-centre,
  which stage 2 follows. If a centred ball is wanted, that is a P term on position, which the origin defers.
- **Stage 5 limits** (tuning inside the stage, not new mechanisms): phase shifts are cosine blends ending 20 ms
  plus one lag before the impact; their peak rate is capped at the stroke's own phase rate; the first fall
  commits after 4 frames. Each was set after a recorded drop-set failure (section 6).
- **Smooth trims.** Follow and tilt changes are cosine moves, not steps. Steps made the arm hit its acceleration
  clamp (`results/20261213-235024-...` and `-235039-...`).
- **Working pose** (0, 0.55, 0.30) m, face up: best-scored and mid-height among the tied points (section 2).
- **Joint acceleration clamp 40 rad/s².** The plan gives no value (UR publishes none for servoJ). It is a
  conservative placeholder, and the 10 ms region is sensitive to it.
- **Camera noise 1.09 mm** from the taped take (the plan quoted 0.7–0.8 mm; see section 4). **Alias
  stretches** 20% of the time. **Stamps exclude latency** (assumes R2's measured latency is subtracted).
- **Contact dropout** implemented as "within 84 ms of a contact, before (ballistic time to reach the paddle) or
  after", which is the plan's 168 ms window, applied causally.
- **Controller's command-path model** uses the cell's lag with a 0.5 dead-time share (the true share is
  randomized 0.3–0.8 per drop).
- **Pass rule** for apexes uses the ball centre's rise above its impact point (same as `spike/events.py`'s `h`).
- **Flight check** in the tests compares at 100–200 ms after release, the bin `spike/replay_mujoco.py` reports.
  At 200 ms exactly the gap is 5.5 mm (section 5).
- **Shared parameter set = defaults**: the candidate search found no better set (section 7). The per-cell
  search is built but wasn't run on the grid.
- **Sweep size**: 20 drops per cell for the full grid (the plan's execution note: a coarse pass first, then
  scale to the time left), and 50 per cell in the denser pass.

## Not done / open

**UR10e (2026-12-14), first:**
- **Measure the UR10e's joint acceleration under servoJ** (R23, with the lag). On the UR10e the nominal set goes
  from 200/200 at the placeholder 40 rad/s² to 162/200 at 20 and 8/200 at 10. The mirror asks for about
  10–16 rad/s² most of the time and 30–60 rad/s² in short peaks (UR10e section 4). If the real arm is well below
  20 rad/s², smooth the mirror's commands or limit them knowing the acceleration, and replace the clamp model
  (a plain rate limiter that oscillates once saturated) before trusting the sim there.
- **The working pose's height above the mounting** (lab question 16): wrist 1 is about 5.5 cm above the base's
  plane in this pose. Re-run the pose search once the bounce point relative to the base is known.
- **Payload variant** (12.5 kg or pre-2021 10 kg, `ARM.md` §2): doesn't change the sim (the arm is kinematic) but
  goes into the payload setting.
- `spike/` scripts and the path-check demo still load the UR5e model.

**Mirror law (third pass, UR5e):**
- **R15 not met everywhere.** 18/40 flat cells reach 95%; the likely lab region (lag 20–100 ms, e_n 0.85–0.92)
  passes 17 of 18. Failing: e_n 0.75–0.80 (runaways and walk-offs), 10 ms lag (the placeholder acceleration clamp
  acts in every run), 120 ms lag (walk-offs). In the order I'd try:
  1. measure the real command path and its jitter (R23): the 10 ms region and the jitter row (81.5%) both hang on
     the placeholder model;
  2. measure e_n with the paddle held (R11): if it is 0.85 or more, the low-e_n cells don't matter;
  3. if they do, add the energy gain and α limits to the per-cell search (the runaways at low e_n point at the
     energy loop); not tried.
- **Low drops.** Below about 19 cm the paddle can meet the ball at 3–4 times the intended speed on the first
  bounce (the ease runs short), 2 of the 3 nominal failures. A gentler start for short falls is the fix to try if
  low drops matter; otherwise drop from at least the target apex.
- **Edge settling.** No centring term: one nominal failure sits at the 50 mm follow limit, and a 20 mm off-centre
  drop on a 1° face settles 28 mm from the paddle's centre (test marked as an expected failure). The outside
  analysis's centring term with a residual-based integral, and a wider follow (±150 mm, after an envelope
  re-check), are the next steps if that starts costing runs.
- **Assumed lag.** An assumed lag 10–20 ms shorter than the true one passed 200/200; the default assumes the
  measured lag exactly. If Saturday's lag measurement has a spread, round it down rather than up.
- **TCP speed limit** (open until R20): 250 mm/s would bite in 1995 of 2000 grid runs, a median 3% of the time.
  The mirror needs ~0.22 m/s at impact by itself, so under such a limit the follow and tilt moves need a speed cap.
- **Grip moment** reached 2.57 N·m in one grid run (clamp acting), above the fingers' 2.00 N·m about Z.
- **Face tilt beyond 1°** not tested; 1° costs nothing.
- **Sensitivity** has no signal at 3 failures in 200; run it in a failing cell (e_n 0.80, or lag 120 ms) if the
  failure factors there matter.
- **`spike/events.py` forgets the track after a 250 ms gap**: still open; 8 of the jitter row's failures were lost
  after a low bounce hidden end to end.
- **Viewer**: the window opened and replayed; I looked at offscreen frames, not the window itself.

**Rhythm era (history):**

- **R15 not met**: no parameter set reaches 95% in most cells. The levers, in the order I'd try them:
  1. measure the real command path (the 10–20 ms region is limited by placeholder clamp and jitter);
  2. drop in time with the stroke. **Measured in the second pass:** the nominal drop set goes from 77% to 92%
     with an on-time release, and to 89.5% with an sd of 60 ms. A cue timed for 25 cm, with drops from
     22–28 cm, gives 96.5%;
  3. a shorter contact-hidden window: if the real paddle hides the ball for less than the racket did, low
     bounces stay visible;
  4. a cap on the trims' paddle speed;
  5. more drops per cell before trusting any single cell's number.
- **Code review (2026-12-14, built-in reviewer over `sim/`; the plugin reviewer needs git).** Six findings.
  Fixed, each with a test: the bounce log's `v_in` was the outgoing velocity (a numpy view overwritten by the
  impact; the controller and the results never read it); the band and sensitivity studies took the sine design's
  release phase for `--shape lowpeak` (lowpeak band re-run, footnote in section 8); `--grid-rcs` crashed on a
  curvature outside the swept four; `--params` ignored the stages stored with the set. **Left open, because
  each changes the controller and would invalidate the recorded results.** Both were **closed in the second
  pass**, and neither fix is kept:
  1. *Stage-4 integral has no anti-windup.* `drift_sum` keeps growing while the tilt is clamped at 6°.
     **Closed, not built:** the tilt never reached its clamp in any failed nominal run (0 of 138 commitments) or
     at any grip-slip rate (0 of 568 at 0.2° per bounce), so anti-windup would never act.
  2. *A failed commit is not retried.* **Closed, built and reverted:** no commit attempt failed in any failed
     run (0 of 46 runs). The retry, plus a commitment for flights with no apex event, scored 154/200, the same
     as without them.
- **Found in the second pass, not fixed** (each needs its own step):
  - the first commitment after a hand drop tilts the face by a median 0.83° from 4 noisy frames, although the
    ball has no sideways speed; drops with a first tilt of 1.5° or more pass 74%. **Fixed for the mirror law in
    the third pass** (level first commitment);
  - `spike/events.py` forgets the track after a 250 ms gap, so after a low bounce hidden end to end the next
    flight gets no events (9 flights in 46 failed runs);
  - a timed release and a level face were measured separately, not together.
- **Per-cell parameter search** on the grid: built (`--search-n`), not run (no gain shown in the 4-cell search).
- **Viewer** (`mjpython -m sim.run --view`): built (`--view` replays the recorded run in the passive viewer). Smoke-checked only: a 3 s run printed its
  summary (pass, 7 bounces) and the viewer process stayed up for 10 s before I stopped it. The window itself
  was not looked at; open it once to check the camera angle and playback speed.
- **Command-path fit on real logs** (Saturday, R23): `command_path.fit_from_log` is tested on synthetic logs only.
- **Sim flight vs the taped take**: the sim ball sits ~5 mm low 200 ms after release (Cd or desk-frame tilt);
  for R11.
- **TCP speed limit** (open question until R20): the low-peak stroke lowers the stroke's peak to 0.27 m/s, but the
  trims still reach ~0.9 m/s. Capping the trims' speed is the next step if the lab limit is low.
- No spin model, no Kalman filter, no drag-aware predictor: no recorded failure pointed at them. (The mirror law,
  listed here before, is now the controller.)
  The tolerance study says the predictor's ~8 ms plateau (R8) is close to the ±10 ms limit, so a drag-aware or
  late-free-g predictor is the first candidate if R8 measures worse.
