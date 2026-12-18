---
title: MuJoCo Bounce Simulation (R11-R16) - Plan
type: feat
date: 2026-12-13
topic: mujoco-bounce-sim
artifact_contract: ce-unified-plan/v1
product_contract_source: ce-brainstorm
origin: docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md
execution: code
---

# MuJoCo Bounce Simulation (R11-R16) - Plan

> **Superseded (2026-12-18).** Written for the UR arms; the cell uses a UFACTORY Lite 6. The current plan is
> `docs/plans/2026-12-18-0020-feat-lite6-cell-plan.md`. Kept as history: its camera and tracking findings still hold.

## Goal Capsule

- **Objective:** On the lab weekend, the UR10e's bounce controller needs no tuning on the arm: Saturday's measured arm lag and paddle restitution select a stored parameter set that has already kept hand-dropped balls bouncing for 10 s in a simulation built to match the real arm, cameras and ball.
- **Means:** A new `sim/` package. It drives a MuJoCo UR10e (a UR5e until 2026-12-14) from a servoJ-like command-path model, resolves ball–paddle impacts with an analytic impact law, feeds the controller a simulated camera stream through the live event code (`spike/events.py`), and sweeps the controller across the plausible reality gap (KTD2, KTD3, KTD7, KTD9).
- **Authority:** The origin plan's Product Contract governs WHAT (R11–R16, Key Decisions). This plan governs HOW. The user's minimal-first rule governs when complexity is added (KTD8). Where this plan and the origin disagree on product behavior, the origin wins and the conflict is recorded under Open Questions.
- **Execution profile:** One autonomous session of about 1–2 hours while the user is away. Run a first pass of U1–U7 end to end with the simplest version of each piece, then spend the remaining time on U8 refinement. Keep U9 (explanations and plan updates) current as each unit lands, not at the end. The repository is not under git: there is no branch, commit or PR. The deliverable is the working tree plus `sim/README.md`.
- **Who finishes:** the executing agent builds and runs everything here. The user reviews `sim/README.md` and the result folders on return, and decides what goes into the origin plan's gates.
- **First pass status (2026-12-14):** U1–U9 done, plus the Hand-E gripper rework. Results are in `sim/README.md`.
- **Second pass (U10–U14, added 2026-12-14 after the user's review):** one session on the MacBook, under an hour of compute. Run the units in order: U10, then U11 and U12 (each gated on U10's evidence, and each kept only if it beats U10's baseline), then U13, then U14. Same stop conditions as below. The user starts this pass.
- **Second pass status (2026-12-14):** U10–U14 done (`sim/README.md`, "Second pass"). The controller is unchanged.
  - U10: the logs changed nothing (41/50); the 200-drop baseline is 154/200.
  - U11: gate open; built, then 154/200 (no gain), so reverted.
  - U12: gate closed (no clamped commitments), so not built.
  - U13: release-time sd 60 ms (92% on time, against 77% today); face tilt 0.5° per axis.
  - U14: nothing to re-run.
- **Rhythm dropped, mirror law adopted (user, 2026-12-14; origin Key Decisions and Current Status "late night"):** the stroke, its timing trims and the timed release are superseded. KTD5's stroke bullets, KTD6, U5's stroke and U6's stage 5 are kept as history. The rhythm code stays runnable only as a baseline for comparison.
- **Third pass (U15–U19, added 2026-12-14): the mirror law.** One session on the MacBook, about 1–2 hours of work. Run U15 to U19 in order. Same stop conditions as below. The user starts this pass. If the mirror law can't beat the rhythm's 154/200 on the same drops after U16, record why and say whether the fallback (the scheduled strike, origin R12) should be the next pass. Don't build the fallback in this pass.
- **Third pass status (2026-12-14):** U15–U19 done (`sim/README.md`, "Third pass: mirror law"). The mirror law is the default; the rhythm stays runnable as a baseline and reproduces its recorded runs. Stop rule not fired.
  - U15: two recorded failures, both fixed. The plain law's turn at contact (paddle met the ball slow or moving down, clamp acting) got a hold and a smooth rejoin. The start's jump onto the mirror path got the α ease-in (step 4's named fix). Stage 1 alone holds the height but passes 0/200 by walk-off (98.5% with a level face).
  - U16: stages 1–4 182/200 against the rhythm's 154/200. The quick walk-offs left came from the first commitment's tilt; keeping the face level there (check 1 of an outside analysis the user pasted mid-pass) gives **197/200**, and it is the mirror's default. The off-centre settling test fails (ball 28 mm from centre, follow at its limit) and is marked as an expected failure. The analysis's centring term, wider follow and Kalman weighting were not built.
  - U17: assumed lag 20 ms short to 10 ms long within 5 points (−20 and −10 ms pass 200/200), impact-point error ≥ 20 mm, jitter ±10 ms 81.5%. The turn at contact needs no more acceleration than the rest of the motion.
  - U18: grid 18/40 cells ≥ 95% (17/18 at lag 20–100 ms, e_n 0.85–0.92), no lag-error axis (±10 ms moves pass rates ≤ 3 points), no envelope violation, a 250 mm/s limit would bite in 1995/2000 runs. Face tilt threshold ≥ 1°. Rhythm sets in `sim/params/rhythm/`.
  - U19: README, origin plan, viewer (window opened; offscreen frames checked). Tests: 95 pass, 1 expected failure.
  - Code review after the pass: ready with fixes, no blocking finding; the four confirmed findings are fixed (`sim/README.md`, section 7). Tests: 104 pass, 1 expected failure.
- **UR10e pass (2026-12-14, after the third pass and the live pipeline):** the user said the lab arm is a UR10e. The sim now runs the Menagerie UR10e (flange at UR's d6 116.55 mm, base and shoulder clamped at 120 °/s, working pose (0, 1.15, 0.30) m); configs saved before load as the UR5e and repeat exactly. U16–U18's studies and the live replay were re-run on it (`sim/README.md`, "UR10e: the lab arm"). The units below describe the UR5e build, and their numbers are the UR5e's.
  - Nominal 200 drops 200/200 (UR5e 197/200); grid 24/40 cells ≥ 95% (UR5e 18/40), 17/18 in the likely lab region; assumed lag ±20 ms within 5 points; face tilt ≥ 1°; no envelope violation.
  - The placeholder acceleration clamp now matters most: 40 rad/s² 200/200, 20 rad/s² 162/200, 10 rad/s² 8/200. The UR10e's servoJ acceleration joins the lag as a Saturday measurement (origin R23).
  - Tests: 117 pass, 1 expected failure. Stored sets: `sim/params/` UR10e, `sim/params/ur5e/` the UR5e's.
- **Stop conditions:**
  - Never touch hardware, the Mac mini, the network, or system-wide installs. The only install allowed is `pytest` into the project's `.venv`.
  - Never write into or modify `runs/`, `calib/` or `spike/`. Read them only.
  - If a requirement can't be met in sim (a sweep region with no passing parameter set, or every R13 stage failing), record the failing region, the failure mode and the evidence in `sim/README.md`, and keep going with the rest. That is a result, not a blocker.
  - Don't add a mechanism that R13's ladder or KTD8 doesn't call for (Kalman filter, drag-aware predictor, spin model; the mirror law is now the controller, 2026-12-14) unless a recorded sim failure demands it, and record that failure first.

---

## Product Contract

### Summary

This plan builds the controller-in-sim stage (origin F1 step 5). The sim models the parts of reality the lab weekend can't tune: the servoJ command lag, paddle restitution, camera delay and noise, calibration errors, and where and when the user drops the ball. The controller only ever sees the simulated camera stream. A sweep across those unknowns produces stored parameter sets, plus the numbers that other stages are waiting for: the R8 tracking gate, the paddle curvature for R10, and the paddle's speed envelope for R16 and R20 (the stroke's in the first two passes, the mirror law's from the third).

Product Contract preservation: origin R11–R16 are carried unchanged. R27–R30 are added here, numbered after the origin's R26 so both documents share one ID space.

### Problem Frame

The arm is available for one weekend and its servoJ lag is unknown until Saturday (origin Problem Frame). The open-loop rhythmic stroke was chosen because it tolerates that lag (origin Key Decisions). That choice only holds if a simulation shows the stroke and its trims work across the whole range of lags, restitutions and camera delays the lab might present.

**Superseded (2026-12-14):** the user dropped the rhythm for a mirror law (origin Key Decisions). The mirror law still depends on the lag: it predicts the ball one assumed lag ahead. So the sweep across lags, with an added axis for error in the assumed lag, still decides whether it works.

The existing MuJoCo code (`spike/sim_follow.py`, `spike/replay_mujoco.py`) has none of that. Its arm follows commands almost instantly, its ball contact is a placeholder (`solref -1e5 -32`, e ≈ 0.85), and it has no stroke, no trims and no sweep.

### Key Decisions

Carried from origin; they govern this plan without change.

- **Bounce strategy: a mirror law, reacting to the ball with no clock.** (session-settled: user-directed, 2026-12-14; see origin Key Decisions.) The paddle's height is `z_nom − α·(ẑ_ball − z_nom)`, with `ẑ_ball` predicted one assumed arm lag ahead and α set from the ball's energy. The fallback, if it fails in sim, is the scheduled strike (Rapp 2011, Hexa-Bouncer). Governs R12, R13, R15.
  - **Superseded: a rhythmic stroke with camera trims** (session-settled 2026-12-12, chosen over Rapp's hit-each-bounce as least sensitive to an arm lag measurable only during the weekend). It was dropped on 2026-12-14. Its numbers in this plan and in `sim/README.md` are history.
- **The controller is tuned across a range of arm delays; Saturday's measurement selects a parameter set.** (see origin: Key Decisions.) Governs R14, R15.
- **Minimal first, stages added only after a shown sim failure.** (session-settled: user-directed — chosen over adopting Rapp's full method up front: "start as simple and minimalistic as possible then add complexity when things fail".) Governs R13 and KTD8.

### Requirements

**Physics and models (origin)**

- R11. Ball drag and paddle restitution use placeholders until measured on the real paddle. The sim sweeps restitution instead of assuming one value.
- R14. The sim models the command path explicitly: a servoJ-like tracking filter plus delay at 500 Hz. It models the cameras with the frame rate, latency, noise and jitter measured so far.

**Controller (origin)**

- R12. The vertical mirror law (paddle height mirrors the ball's predicted height one assumed lag ahead, α set from the ball's energy) holds the bounce height across a usable band of error in the assumed lag. (Rewritten 2026-12-14; it was an open-loop stroke with the paddle slowing down at impact.)
- R13. Camera trims are added as staged in the origin's R13 ladder, redone for the mirror law on 2026-12-14: vertical mirror, follow sideways, reflection-law tilt, integral term, then later stages only after a shown failure. Each stage is added only after the previous one is shown to fail in sim, with one commitment per bounce for the sideways trims. (The rhythm ladder's stage 1, open-loop stroke, and stage 5, timing trim with per-bounce fallback, are superseded.)
- R15. At every point of a swept range of command delays and restitution values, the controller bounces a hand-dropped ball for at least 10 s, including a low-energy drop, and each point has a stored parameter set.
- R16. The paddle's motion stays inside the motion envelope (clear of the inner cylinder, full extension and wrist alignment, elbow within ±160°), at speeds that plausible safety limits won't scale down.

**Outputs for other stages (added)**

- R27. Every sim run and sweep writes its inputs, seed and results to a new result folder, and never writes into `runs/`.
- R28. The sim states how much impact-prediction error the controller tolerates, as a function of commit time. That number is the R8 accuracy gate.
- R29. The sim recommends the R10 paddle curvature, and the stroke's frequency, amplitude, peak TCP speed and acceleration. **From the third pass:** the mirror law's α0, energy gain and `z_nom`, its travel, and its peak TCP speed and acceleration.
- R30. `sim/README.md` explains every step (what it does, why it's built that way, how to run it, what came out) well enough for the user to present it.

### Acceptance Examples

- AE1 (origin, rewritten 2026-12-14). **Covers R12, R13.** Given a ball falling toward the paddle with no clock running, when its predicted height one arm lag ahead comes down toward `z_nom`, then the paddle is already rising at about α times the ball's speed and meets it at `z_nom`, and it sinks again as the ball climbs.
- AE6 (origin, added 2026-12-14). **Covers R12.** Given a bounce lower than the 25 cm target, when the ball falls toward the paddle, then the energy term raises α and the apex returns toward 25 cm within a few bounces.
- AE4. **Covers R15.** Given a sweep cell with lag 120 ms and restitution 0.75, when 50 randomized drops run with that cell's stored parameter set, then at least 95% keep bouncing for 10 s with the apex inside 20–30 cm over the last 3 s, or the cell is reported as failing with its failure modes.
- AE5. **Covers R15.** Given a ball released 15 cm above the paddle face (below the 25 cm target apex), when it lands on the paddle, then it climbs to the target apex within a few bounces or the run is counted as a low-energy failure.

### Scope Boundaries

**Non-goals (considered, not built)**

- **MuJoCo soft contact as the main impact model.** The time-constant `solref` form gained energy in this session's test (e = 4.7–35). The direct form works but its restitution has to be calibrated per setup, and MuJoCo can't collide a concave mesh. It is kept only as a cross-check (U8). This would change if the analytic law disagreed with the cross-check by more than a few percent.
- **Kalman filter, drag-aware predictor, spin (Magnus) model.** (The mirror law was on this list until 2026-12-14, when the user adopted it as the controller.) They are outside R13's ladder, and recorded data (R8 table, origin) shows the plain parabola predictor at 3–8 mm. They would come in only after a recorded sim failure that points at them. An outside draft's "Steps 3–4" (a 6-state Kalman filter, an energy-modulated mirror law, and a live ZMQ hand-off into MuJoCo) was reviewed on 2026-12-14 and not adopted; the reasons are under Sources.
- **Menagerie position servos as the arm dynamics.** They sag about 5 mm under gravity and track almost instantly, unlike the real arm (KTD2).
- **Apex-height (energy) regulation.** The origin defers bounce-height control. The passive stroke pulls a too-high or too-low drop back to the target apex by a factor of about e per bounce, so at e 0.92 a 45 cm drop needs several seconds to settle. KTD9's pass rule therefore judges the apex only over the last 3 s of a run. This would change if drops still miss the band at 10 s. **Changed 2026-12-14:** the mirror law's energy term holds the apex at the target as part of the law (R12). Choosing a different bounce height stays deferred.

**Deferred to Follow-Up Work**

- Live pipeline on Windows with real cameras (R17), URSim replay of the setpoint stream (R18), camera-to-robot calibration rehearsal (R19).
- Fitting the command-path model to Saturday's `target_q`/`actual_q` logs (R23). This plan builds the fitting function and tests it on synthetic logs only.
- Replacing swept placeholders with measured paddle restitution and drag (R11) once the paddle exists.

---

## Planning Contract

### Key Technical Decisions

- KTD1. **New `sim/` package; `spike/` is read-only and its event code is reused.** The controller consumes `spike/events.py` `BounceEvents` exactly as the live tracker does, so the sim exercises the event timing, the 58 ms impact-event lag and the release logic that will run on the weekend. `sim/` imports it by path and doesn't copy it.
- KTD2. **The arm is driven kinematically from a command-path model.** Every physics step, the arm joints' `qpos`/`qvel` are set from the model's output. The Menagerie model supplies kinematics, geometry and the viewer; its actuators and gravity play no part. This session's check showed a kinematically driven paddle (joint or mocap) hands its velocity to the ball correctly (2.96 m/s out, 2.96 expected).
- KTD3. **Ball–paddle impacts use an analytic impact law.** Each physics step checks the ball's distance to the paddle surface (flat disc, or a spherical cap of radius `Rc`), and on approach replaces the ball's velocity:
  - normal component relative to the paddle: −e_n times incoming;
  - tangential component relative to the paddle: e_t times incoming;
  - the paddle's velocity is taken at the contact point.
  The ball is a MuJoCo free body with contacts off. Restitution is then an exact, sweepable parameter, independent of the time step, and the concave paddle is a formula rather than a mesh.
- KTD4. **Ball flight is gravity plus quadratic drag, with no spin.** Drag is F = −½ρ·Cd·A·|v|·v with Cd 0.47 and ρ 1.2, applied through `xfrc_applied` as in `spike/replay_mujoco.py`. With that model the release-launched sim stayed within 1.6 mm of real flights (origin, `anipose-setup.md` "Bounce events"). Rates: physics 0.5 ms, control 500 Hz, camera 120 Hz.
- KTD5. **Command-path model: dead time plus a critically damped second-order filter per joint, then joint speed and acceleration limits.**
  - Swept range of total effective lag: 10–120 ms, densest at 20–80 ms, with ±2 ms jitter. The one direct measurement is about 34 ms at lookahead 0.03 s and gain 1200; long lookahead with low gain gives 80–170 ms (research dossier, Sources).
  - Amplitude compensation: the commanded stroke amplitude is divided by the model's gain at the stroke frequency.
  - No phase compensation for the open-loop stroke: the ball locks to the paddle's actual motion. The timing trim (stage 5) uses the model's phase to convert a desired actual impact time into a commanded one.
  - **Superseded with the rhythm (2026-12-14):** the two bullets above. The mirror law compensates the lag by predicting the ball one assumed lag ahead. The assumed lag is the true lag plus a swept error (U17).
- KTD6. **Stroke: the paddle's actual height follows a sinusoid.** **Superseded (2026-12-14): the rhythm was dropped for the mirror law (U15). Kept as history.**
  - The period equals the flight time for the target apex: about 2.2 Hz for 25 cm.
  - The impact phase is chosen so the paddle moves up at (1−e)/(1+e) of the ball's impact speed and accelerates at about −g/2.
  - The stability window is −2g(1+e²)/(1+e)² < a_impact < 0, about −9.9 to 0 m/s² for e 0.7–0.9, with error contraction e per bounce across most of the window (Holmes 1982; Ronsse & Sternad 2010).
  - Starting numbers: amplitude about 3 cm, peak paddle speed about 0.4 m/s, peak acceleration about 5.5 m/s². Drag shifts the required impact speed a little, and the sim trims it.
  - This session's 1-D check (no drag, random drop height 12–40 cm and random stroke phase) captured 50–68% of drops at −g/2, against 0–20% at 0.75 of the bound. So open-loop capture of a random-phase drop is the expected first failure (Risks).
- KTD7. **The camera model comes from recorded takes, and the controller never sees true ball state.**
  - 120 Hz with ±1 ms jitter, about 4% late frames and one-frame timestamp aliasing (origin R7 status).
  - Per-frame position noise from arc-fit residuals (`rms_m` ≈ 0.7–0.8 mm in `runs/20261213-191657-track3d-paddle-taped/events.jsonl`).
  - Frames dropped around contact. The default window comes from the recorded racket-hidden contacts (104–168 ms, `anipose-setup.md` "Bounce events"), not a short guess.
  - Glass-to-glass latency swept 10–40 ms, since R2 hasn't measured it.
  - A calibration error between the camera frame and the robot frame: ±5 mm and ±0.5°.
  - The stream goes into `BounceEvents` (KTD1). Its impact and apex events segment the flights.
  - The controller predicts each next impact from the simulated frames of the current flight seen up to the commit point: a parabola fit with g fixed at 9.81 (the `spike/r8_predict.py` "fixed" model). That matches how R8 measured prediction error against frames seen, so the R28 tolerance and the R8 data compare directly.
- KTD8. **Each R13 stage is gated by its failure mode.**
  - The gate test is the drop set (KTD9) at nominal reality parameters.
  - Every failed run gets a failure-mode label: dead ball, apex runaway, period doubling, walk-off, or missed paddle.
  - The next stage added is the lowest one in the ladder that addresses the dominant failure mode. Lateral modes map to stages 2–4; vertical and phase modes map to stage 5. **Mirror law (2026-12-14):** lateral modes still map to stages 2–4. Vertical modes (dead ball, apex runaway) first go to stage 1's tuning (α0, energy gain, look-ahead), then to the later stages in the origin's R13.
  - Each addition is recorded in `sim/README.md` with the failing numbers, and every stage stays switchable so earlier stages can be re-run.
- KTD9. **The sweep is a grid on the R15 axes with Monte Carlo inside each cell.**
  - Grid: lag {10, 20, 30, 40, 60, 80, 100, 120} ms × e_n {0.75, 0.80, 0.85, 0.90, 0.92} × paddle curvature {flat, Rc 2.0, 1.0, 0.6 m}.
  - Inside each cell, ≥ 50 drops randomize:
    - release point within 30 mm of the paddle centre;
    - release height 15–45 cm above the face;
    - stroke phase at release (rhythm only; the mirror law has no phase);
    - the split of the cell's total lag between dead time and filter (dead-time share 0.3–0.8), since Saturday's fit may land anywhere in it;
    - e_t 0.6–1.0, Cd ±20%, camera latency and noise, calibration errors, and a TCP tilt bias up to ±1°.
  - A run passes when the ball keeps bouncing 10 s with the apex in 20–30 cm over the last 3 s. A cell passes at ≥ 95% of its drops.
  - Parameter sets: one shared set is preferred. A cell gets its own set only where the shared set fails, found by a small search over at most four controller parameters.
  - The 0.6 m curvature satisfies the derived bound Rc > 2H for bounded lateral motion (H = apex). That bound is the dossier author's own derivation; the sim checks it.
- KTD10. **Tests use pytest in the project `.venv`.** Physics and model units get analytic unit tests. Integration tests run short headless sims.
- KTD11. **Everything runs on the MacBook.** MuJoCo steps this model at about 180k steps/s (measured this session), so a 10 s run takes under 1 s and a full sweep takes minutes over 12 processes. The Mac mini isn't needed.
- KTD12. **Results layout.** Each run or sweep writes to `sim/results/<YYYYMMDD-HHMMSS>-<label>/` (config, seed, summary JSON, per-bounce log), and a folder is never reused (R27). Stored parameter sets go to `sim/params/`, indexed by lag, e_n and paddle curvature.

### High-Level Technical Design

Data flow inside one run. Rates are per KTD4.

```mermaid
flowchart TB
  DROP[Drop generator: position, height, stroke phase] --> BALL
  BALL[Ball state: MuJoCo free body, gravity + drag] --> IMPACT{Analytic impact law vs paddle surface}
  IMPACT --> BALL
  BALL --> CAM[Camera model 120 Hz: noise, jitter, late frames, contact dropout, latency, calibration error]
  CAM --> EV[spike/events.py BounceEvents]
  EV --> CTRL[Staged controller: one commitment per bounce]
  STROKE[Stroke generator: sinusoid, amplitude / gain at stroke freq] --> TGT
  CTRL --> TGT[Paddle target pose 500 Hz]
  TGT --> IK[IK to target_q]
  IK --> CP[Command-path model: dead time + 2nd-order filter + joint limits]
  CP --> ARM[MuJoCo arm qpos/qvel set kinematically]
  ARM --> IMPACT
  ARM --> ENV[Envelope monitor R16]
  BALL --> LOG[Per-bounce log + run summary]
  ENV --> LOG
```

Stage gating (KTD8). The executor walks this loop until the drop set passes or the ladder runs out.

```mermaid
flowchart TB
  S[Run drop set at nominal reality] --> P{>= 95% pass?}
  P -->|yes| DONE[Freeze stage, go to sweep]
  P -->|no| M[Label failure modes]
  M --> L{Dominant mode}
  L -->|walk-off / missed paddle| LAT[Add next lateral stage: 2 follow, 3 tilt, 4 integral]
  L -->|dead ball / runaway / period doubling / wrong phase| TIM[Add stage 5: timing trim + per-bounce fallback]
  LAT --> R[Record failing numbers in sim/README.md]
  TIM --> R
  R --> S
  L -->|ladder exhausted| REC[Record as unmet; continue to sweep with best stage]
```

### Output Structure

```text
sim/
  __init__.py
  README.md          explanations, run commands, results log (R30)
  config.py          parameter dataclasses, JSON load/save
  impact.py          analytic impact law, paddle surfaces
  scene.py           MuJoCo model, working pose, IK, envelope checks
  command_path.py    servoJ-like model, frequency response, fit to logs
  camera.py          camera model and event adapter
  stroke.py          stroke design from apex, e, a_impact
  controller.py      staged controller (R13)
  world.py           one run: loop, drop, termination, metrics
  run.py             CLI: single run, viewer, optional video
  sweep.py           grid sweep, parameter search, summary tables
  params/            stored parameter sets
  results/           one folder per run or sweep
  tests/             pytest tests
```

### Assumptions

- "Zero shot" means arriving at the lab with parameter sets that need no on-arm tuning beyond Saturday's selection (R22–R23), not a learned policy.
- "Implement everything" covers R11–R16 in sim plus R27–R30. It does not cover the live pipeline, URSim or anything on Windows.
- The working bounce point sits 0.45–0.55 m from the base axis with the paddle face up. The exact pose is chosen in U2 against R16 and is a lab-setup input, not a measured fact.
- The target apex is 25 cm. For the rhythm, the stroke ran before the drop. **From 2026-12-14:** the paddle waits at the mirror's start pose when the ball is dropped (origin Success Criteria: "dropped by hand onto the paddle").
- Placeholder ranges stand in for unmeasured quantities: e_n 0.75–0.92, e_t 0.6–1.0, glass-to-glass latency 10–40 ms. They are replaced when R2 and R11 measure them.

### Risks

| Risk | Effect | Mitigation |
|---|---|---|
| (Rhythm, superseded 2026-12-14) Open-loop stroke captures only about half of random-phase drops (1-D check, KTD6) | Stage 1 fails the drop set | Expected. KTD8 routes it to stage 5's per-bounce timing, applied to the first impact |
| Mirror law runs on a lag the arm doesn't have (assumed lag wrong by 10–20 ms) | Impact speed off by ~1 cm/s per 10 ms; the energy term may not keep up | U17 sweeps the lag error and gives the accuracy Saturday's lag measurement needs |
| Mirror law needs the ball while it is hidden (up to 168 ms around contact) | Paddle has no input through contact and the start of the rebound | U15 runs the mirror on the fitted parabola and, until the new flight has a fit, on the rebound predicted from the impact law |
| Velocity reversal at contact (about 0.4 m/s step) exceeds the Hand-E acceleration limits | Paddle late into the next flight | U17 reports commanded and actual acceleration around contact and whether the clamp acts |
| Lab sets a TCP speed limit near 250 mm/s (UM's hand-guiding recommendation, `ARM.md` §9) | The ~0.4 m/s stroke peak gets speed-scaled and the paddle arrives late | U5 reports peak TCP and elbow speed, and U8 tries a stroke shape whose peak is just above the impact speed. Open Question until R20 answers |
| Analytic impact law misses something soft contact captures | Sim is optimistic | U8 cross-check against MuJoCo direct-form contact on the flat paddle |
| No spin state | Tangential behavior is approximate | e_t is swept 0.6–1.0. A spin model is added only after a recorded failure |
| servoJ is not a delay plus second-order filter | Wrong parameter set selected on Saturday | Sweep covers 10–120 ms total lag with the dead-time/filter split randomized per drop (KTD9). The fit function (U3) reports its residual so a bad fit is visible on Saturday |
| `BounceEvents` assumes desk-frame z-up input | Wrong events | The camera model emits points in a desk-like frame (z up) and the controller converts events to the robot frame with the (perturbed) camera-to-robot transform |

### Open Questions

- **Lab TCP or elbow speed limit (needs R20):** if it is ≤ 0.4 m/s, the stroke shape must change. Not blocking: U8 explores the low-peak stroke. **For the mirror law:** U18 reports its peak speed against the same limit.
- **Real servoJ settings:** lookahead and gain decide where in the 10–120 ms range the arm sits. They are chosen on Saturday from the sweep's passing region. Not blocking.
- **Stage order (confirm on return):** R13 adds each stage "after the previous one is shown to fail". KTD8 reads that as "after a shown failure the stage addresses", so a vertical or phase failure can go from stage 1 straight to stage 5 without building the lateral stages 2–4 first. This follows the minimal-first rule, but it is a reading of the user's ladder. Not blocking: the executor records which stages were skipped and why.
- **Moot (2026-12-14), timed release:** the mirror law has no phase for a drop to match. As it stood: if a drop timed to a cue passes far more often than a free drop, adopting it changes the lab's drop protocol (origin Success Criteria: "a ball dropped by hand onto the running stroke"). U13 only measures the effect. Not blocking.

---

## Implementation Units

### U1. Physics core: parameters, impact law, ball drag

- **Goal:** pure-numpy ball and impact physics with explicit, sweepable parameters.
- **Requirements:** R11, R27; KTD3, KTD4, KTD10.
- **Dependencies:** none.
- **Files:** `sim/__init__.py`, `sim/config.py`, `sim/impact.py`, `sim/tests/test_impact.py`.
- **Approach:**
  1. `config.py` holds one dataclass per concern (physics, command path, camera, stroke, controller, drop) with JSON round-trip, so every result folder can store the exact inputs.
  2. `impact.py` gives the paddle surface as a function of paddle pose and curvature (flat or spherical cap): height at a point, unit normal at a point, and the velocity of that surface point. The impact law applies e_n and e_t relative to the paddle velocity at the contact point, and only when the ball is approaching.
  3. Install pytest into `.venv` (project-local, allowed by the Goal Capsule).
- **Patterns to follow:** drag constant and `xfrc_applied` use in `spike/replay_mujoco.py`.
- **Test scenarios:**
  - Ball falling straight down at 2 m/s onto a still flat paddle with e_n 0.85 leaves at 1.7 m/s upward, with no horizontal velocity.
  - Paddle moving up at 0.5 m/s with ball in at 2.4 m/s leaves at 0.85·2.9 + 0.5 = 2.965 m/s.
  - A ball moving away from the surface (separating) is left unchanged.
  - Oblique impact on a flat paddle with e_t 1.0 keeps the horizontal velocity; with e_t 0.6 it scales the horizontal velocity relative to the paddle by 0.6.
  - Spherical cap, Rc 1.0 m: a ball landing 50 mm off-centre gets a normal tilted by about 0.05 rad toward the centre, and the outgoing horizontal velocity points back toward the centre.
  - Config round-trip: save to JSON, load back, and get equal objects.
- **Verification:** tests pass. The impact law matches the hand-computed values above to 1e-9.

### U2. Scene, working pose, IK and envelope checks

- **Goal:** a MuJoCo UR5e with a visual paddle and a non-colliding ball, a chosen working pose, a converged IK, and an R16 envelope monitor.
- **Requirements:** R16, R29; KTD2.
- **Dependencies:** U1.
- **Files:** `sim/scene.py`, `sim/tests/test_scene.py`.
- **Approach:**
  1. Build from `third_party/mujoco_menagerie/universal_robots_ur5e/scene.xml` with `MjSpec`. Mount the paddle at the flange as `spike/sim_follow.py` does (flange offset, `FLANGE_QUAT`), as a visual-only geom with a `paddle_face` site. Ball: free joint, `contype` and `conaffinity` 0.
  2. Search for a working pose with the paddle face up, 0.45–0.55 m from the base axis, that keeps every R16 margin over the stroke's full range (±6 cm vertical, ±5 cm lateral, ±6° tilt): elbow within ±160° with margin, `wrist_2` at least 20° away from 0 and ±180°, reach under 0.85 m with margin, and distance from the base axis at least 0.30 m.
  3. IK: damped least squares iterated to convergence at each control tick, seeded from the previous solution. Don't use `sim_follow.py`'s six fixed iterations, and don't use the outside draft's gain-limited single step: either one would add lag that the arm doesn't have.
  4. The envelope monitor reports per-run peak joint speeds, peak TCP and elbow speed, peak TCP acceleration, minimum margins, and the Jacobian condition number.
- **Patterns to follow:** `spike/sim_follow.py` `build_model` and `Follower.ik`. `spike/sim_pick.py` for `MjSpec` body edits.
- **Test scenarios:**
  - At the working pose, the paddle normal is within 0.1° of vertical and the face is at the configured point within 0.1 mm.
  - IK round-trip: 200 random targets within the stroke envelope converge to < 0.1 mm and < 0.05° error.
  - Envelope: a commanded elbow angle of 165° is reported as a violation. A target 0.2 m from the base axis is reported as an inner-cylinder violation.
  - A model with the ball added compiles. The ball is at its initial position with zero velocity.
- **Verification:** tests pass. `sim/README.md` records the chosen pose (joint angles, face position) and its margins.

### U3. Command-path model (servoJ-like)

- **Goal:** turn a 500 Hz `target_q` stream into `actual_q` and `actual_qd` with dead time, filtering, limits and jitter; give its frequency response; fit it to logs.
- **Requirements:** R14, R15; KTD5.
- **Dependencies:** U1.
- **Files:** `sim/command_path.py`, `sim/tests/test_command_path.py`.
- **Approach:**
  1. State per joint: a ring buffer for dead time, then a critically damped second-order filter, then joint speed and acceleration clamps. The clamps start at the UR5e's π rad/s; the acceleration limit is a parameter.
  2. Parameterise by total effective lag and split it between dead time and the filter, so the sweep's lag axis is a single number. Add a jitter option.
  3. `frequency_response(f)` returns gain and phase. The stroke (U5) uses the gain, and the timing trim (U6) uses the phase.
  4. `fit_from_log(t, target_q, actual_q)` returns dead time, filter time constant and residual. It is tested on synthetic logs only (Saturday use is R23).
- **Test scenarios:**
  - A step on one joint: with 30 ms dead time, output is unchanged for 30 ms, then rises without overshoot.
  - A 2.2 Hz sinusoid at steady state: measured gain and phase match `frequency_response(2.2)` within 1% and 1°.
  - A commanded jump larger than the speed limit allows is rate-limited, and the clamp is counted in the run log.
  - Fit round-trip: a synthetic log generated with lag 50 ms is fitted back to 50 ± 2 ms with a small residual. Noise of 0.1 mrad still fits within ± 5 ms.
- **Verification:** tests pass.

### U4. Camera model and event adapter

- **Goal:** produce the camera stream the controller sees, and the events from it.
- **Requirements:** R14, R28; KTD1, KTD7.
- **Dependencies:** U1.
- **Files:** `sim/camera.py`, `sim/tests/test_camera.py`.
- **Approach:**
  1. Sample the true ball position at 120 Hz with timestamp jitter, late frames and aliasing, Gaussian noise, dropout near contact, and the latency before a frame is available to the controller.
  2. Map into a perturbed desk-like frame (z up) so calibration error is real.
  3. Feed each available frame into `spike/events.py` `BounceEvents` in time order. Pass its impact and apex events to the controller, converted back to the robot frame with the nominal (unperturbed) transform: the controller doesn't know the calibration error.
  4. Default noise and frame statistics come from the taped take (`runs/20261213-191657-track3d-paddle-taped/track.csv` and `events.jsonl`), read only. Record how they were derived in `sim/README.md`.
- **Patterns to follow:** `spike/events.py` module docstring for input conventions. `spike/r8_predict.py` for reading takes.
- **Test scenarios:**
  - A noiseless, zero-latency camera on a synthetic ballistic bounce sequence yields one impact and one apex event per bounce, with impact times within 2 ms of the truth.
  - With 25 ms latency, every event's availability time is ≥ 25 ms after its frame time, and no event is delivered early.
  - A 5 mm calibration offset shifts event positions by 5 mm in the controller's frame.
  - Dropout covering ±20 ms around contact still yields impact events (events.py bridges gaps).
  - With the default 168 ms dropout, impact and apex events still arrive for every bounce, and their availability times are logged (the impact event may arrive close to the apex event).
  - The noise fitted from the taped take is between 0.3 and 2 mm (sanity bound, not a target).
- **Verification:** tests pass. The noise and frame statistics used are recorded with their source take.

### U5. Stroke and the run loop (first full pass, stage 1; the stroke is superseded, 2026-12-14)

- **Goal:** a complete headless run with the open-loop stroke, plus a CLI and viewer, producing the R12 timing band and the stroke envelope.
- **Requirements:** R12, R16, R27, R29; KTD4, KTD6, KTD11, KTD12.
- **Dependencies:** U1, U2, U3, U4.
- **Files:** `sim/stroke.py`, `sim/world.py`, `sim/run.py`, `sim/tests/test_stroke.py`, `sim/tests/test_world.py`.
- **Approach:**
  1. `stroke.py` designs the sinusoid from target apex, e_n and target a_impact (KTD6), and returns the commanded profile with amplitude compensation from U3.
  2. `world.py` runs one episode:
     - start the stroke;
     - drop the ball per the drop config;
     - step physics at 0.5 ms with drag and the impact law;
     - run control at 500 Hz (stroke + controller → IK → command path → arm), and the camera at 120 Hz;
     - stop at 10 s (configurable) or on a loss, labelled with a failure mode (KTD8).
  3. Per-bounce log: impact time, position, paddle velocity and acceleration at impact, the ball's v_in and v_out, and the apex. The summary holds survival time, pass/fail, apex statistics over the last 3 s, the failure mode and the envelope numbers.
  4. `run.py`: `--headless` writes a result folder. `--view` uses `mujoco.viewer.launch_passive` under `mjpython` on macOS.
- **Execution note:** get one run working end to end with every model at its simplest setting before tuning anything. The first-pass goal is a complete, honest loop, not a passing number.
- **Test scenarios:**
  - Stroke design at apex 0.25 m, e 0.85, a_impact −4.9: period 0.451 s ± 1 ms, paddle speed at impact (1−e)/(1+e)·v within 1%, acceleration at impact −4.9 ± 0.05 m/s².
  - Physics check without arm motion: a ball dropped from 0.3 m on a still flat paddle, e 0.85, no drag, gives a first rebound apex of 0.85² × 0.3 within 1 mm.
  - With drag on, the same drop rebounds lower than without drag. Flight timing matches a reference integration within 1 ms.
  - Flight check against reality: launching the sim ball at a recorded `release` from the taped take keeps it within 5 mm of the recorded arc 200 ms later (median over the take). This mirrors the origin's 1.6 mm result.
  - A ball dropped from 0.25 m exactly at the designed phase onto the stroke, lag 0, perfect camera, survives 10 s with the apex within 1 cm of 25 cm.
  - A ball dropped 10 cm beside the paddle edge is labelled "missed paddle" at the first impact.
  - The run writes a new result folder each time. Two runs with the same seed give identical summaries.
- **Verification:** tests pass. The R12 timing band is reported in `sim/README.md`: the range of impact-phase error, set by shifting the drop phase, over which the apex settles back to 25 cm. The README also gives peak TCP speed, peak acceleration and the stroke numbers.

### U6. Staged controller (R13 ladder; rhythm-era, superseded 2026-12-14 and replaced by U15–U16)

- **Goal:** add trims only as the drop set's failure modes demand, per KTD8.
- **Requirements:** R13, AE1, R28; KTD5, KTD8.
- **Dependencies:** U5.
- **Files:** `sim/controller.py`, `sim/tests/test_controller.py`.
- **Approach:**
  1. Run the drop set at nominal reality (lag 40 ms, e_n 0.85, flat paddle, default camera) with stage 1, and label the failures.
  2. Add the stage KTD8 selects, re-run, and record in `sim/README.md` which stage failed, the mode counts, and what was added. Repeat.
  3. Stage designs follow the origin's R13:
     - Stage 2 moves the paddle's horizontal set point toward the predicted impact point, rate-limited.
     - Stage 3 tilts the normal to normalize(v_out − v_in), with v_out straight up at the target apex speed, clamped to ±6°.
     - Stage 4 adds an integral term on impact-position error to the tilt.
     - Stage 5 converts the predicted impact time into a stroke phase shift, through the command-path phase (KTD5). When the predicted phase error exceeds the band from U5, it times that bounce's stroke from the prediction (AE1). This includes the first impact after a drop.
  4. Every stage computes its trims once per bounce at a commit point (a configurable delay after the apex event) and holds them until the next commitment.
  5. R28: add an error (impact time ± dt, position ± dx) to the commit-point prediction (KTD7), and find the largest error at which the drop set still passes, for two or three commit times. That is the tolerance the R8 gate compares against.
- **Patterns to follow:** `spike/r8_predict.py` `fit` and `at_height` for the fixed-g prediction (KTD7). Origin R8 notes that free g only helps after ~25 points, so it isn't used before a recorded failure.
- **Test scenarios:**
  - Stage 3: an incoming ball with v_in (0.1, 0, −2.2) m/s gives a normal tilted toward −x by atan(0.1/(2.2 + v_out)) ± 0.01°, within the ±6° clamp.
  - Stage 4: a constant 5 mm impact offset over 10 bounces drives the integral term so the mean offset falls below 1 mm in steady state.
  - Commitment: trims change only at commit points. Between two commits the commanded tilt and phase are constant.
  - Covers AE1. Stage 5: a ball arriving 60 ms late against the rhythm makes the next stroke shift by the predicted error (after the phase conversion), and the rhythm resumes once the error is inside the band.
  - With every stage switched off, the controller output equals the open-loop stroke exactly (stage switches don't leak).
- **Verification:** tests pass. The nominal drop set passes at ≥ 95%, or the README records the ladder as exhausted with the failure-mode evidence. The R28 tolerance table is written.

### U7. Sweep and stored parameter sets

- **Goal:** prove R15 across the reality gap and store a parameter set for every cell.
- **Requirements:** R15, AE4, AE5, R29; KTD9, KTD11, KTD12.
- **Dependencies:** U6.
- **Files:** `sim/sweep.py`, `sim/params/`, `sim/tests/test_sweep.py`.
- **Approach:**
  1. Run the KTD9 grid with multiprocessing. Each cell runs its Monte Carlo drop set with the shared parameter set.
  2. For failing cells, run a small search over at most four controller parameters (target a_impact, commit delay, stage-3 gain cap, stage-5 band) and keep the best set.
  3. Write per-cell pass rates, failure-mode counts, envelope peaks and the chosen parameter set. The summary table goes into `sim/README.md`, with failing cells named explicitly.
  4. Recommend a paddle curvature (R29) from the curvature axis: the flattest curvature that passes everywhere, or "flat" if curvature doesn't help (Reist's abstract reports curvature didn't significantly improve impact spread).
- **Execution note:** time one cell first, then run a coarse pass (about 20 drops per cell) before the full grid, and scale drops per cell to the remaining time. The run time per drop includes the Python IK and the event refits, not just MuJoCo stepping.
- **Test scenarios:**
  - A two-cell, five-drop mini sweep runs end to end, writes a result folder and a parameter file per cell, and gives the same numbers when re-run with the same seed.
  - The parameter-set lookup takes a measured (lag, e_n) plus the built paddle's curvature, returns the nearest stored cell for that curvature, and refuses (with a clear message) a point outside the swept range.
  - Covers AE5. The drop generator's low-energy share (release below the target apex) is at least 20% of drops in every cell.
- **Verification:** the full sweep finishes and the summary table exists, with every cell marked pass or fail. The parameter-set lookup works for a few sample Saturday measurements.

### U8. Refinement (second pass)

- **Goal:** use the remaining time to make the first pass more trustworthy and more useful for the lab, in this priority order:
  1. **Cross-check the impact law** against MuJoCo's own contact on the flat paddle (direct-form `solref` around −1e6/−100 at 0.5 ms, calibrated to the same e_n with a still paddle, then compared with a moving paddle). Report the agreement of apex sequences.
  2. **Low-peak-speed stroke** (Open Question on lab speed limits): a smooth profile whose peak speed is close to the impact speed. Compare its capture rate and stability with the sinusoid.
  3. **Sweep density:** densify around failing or marginal cells and the 20–80 ms band, and raise drops per cell where pass rates sit near 95%.
  4. **Sensitivity table:** which randomized factor (e_t, Cd, camera latency, calibration error, TCP tilt) most often appears in failures. This tells the lab weekend what to measure most carefully.
  5. **Video for presenting:** `run.py --video` renders one passing and one failing run to mp4 offscreen with `mujoco.Renderer` and OpenCV (both in `.venv`).
- **Requirements:** R14, R15, R16, R29, R30.
- **Dependencies:** U7.
- **Files:** `sim/run.py`, `sim/stroke.py`, `sim/sweep.py`, `sim/tests/test_crosscheck.py`.
- **Test scenarios:**
  - Cross-check: for a still flat paddle and e_n 0.85, MuJoCo direct-form contact and the analytic law give apex sequences within 3% over five bounces from 0.3 m.
  - Low-peak stroke design: its peak speed is at most 1.3× the impact speed, and the paddle speed and acceleration at impact match the design within 1%.
  - Video: the rendered file exists, has the expected frame count for its duration, and is non-empty.
- **Verification:** each finished item has a short result paragraph in `sim/README.md`. Unfinished items are listed as not done.

### U9. Explanations and origin-plan updates

- **Goal:** the user can understand and present every step on return, and the origin plan reflects the results.
- **Requirements:** R30, R27, R28, R29.
- **Dependencies:** grows with each unit. Final edit after U8.
- **Files:** `sim/README.md`, `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`.
- **Approach:**
  1. In `sim/README.md`, give each unit a section: what it does, why it's built that way (cite the KTD and the evidence), the command to run it, and its numbers.
  2. Add a "Results" section with the sweep table, the R8 tolerance table, the curvature and stroke recommendation, the stage ladder's record, and a "not done / open" list.
  3. In the origin plan, update in place (living-plan rule):
     - short status lines under R12–R16;
     - the R8 gate value;
     - answers to its "Deferred to Planning" items on stroke numbers, curvature and sweep ranges;
     - a "Next" pointer.
     Don't rewrite unrelated sections.
- **Test expectation:** none -- documentation only. Check it against the result folders it cites.
- **Verification:** every number in the README traces to a result folder path. A reader can run each step from its section.

### Second pass (U10–U14, added 2026-12-14)

The first pass left the nominal Hand-E drop set at 41/50 and R15 unmet (`sim/README.md`, "Gripper-held standard paddle"). The user's review on 2026-12-14 chose these next steps over an outside draft's Kalman filter and mirror law (Sources). U10 gathers the evidence. U11 and U12 fix the two open code-review findings, but only where U10's evidence points at them. U13 gives the lab two protocol numbers. U14 re-runs and records. The minimal-first rule still holds: U11 and U12 change existing commit and integral logic. They add no new mechanism, and each one stays only if it beats the baseline.

### U10. Failure logs and missed-commitment counts

- **Goal:** every drop-set failure can be traced to its bounces and commitments, so U11 and U12 are chosen from evidence.
- **Requirements:** R13, R27; KTD8.
- **Dependencies:** U6.
- **Files:** `sim/controller.py`, `sim/world.py`, `sim/sweep.py`, `sim/tests/test_world.py`, `sim/tests/test_sweep.py`.
- **Evidence so far:** stored drop sets keep only run summaries. The 9 failures in the nominal Hand-E drop set (`sim/results/20261214-005844-hande-dropset-nominal-tilt20`, 41/50) split into two groups:
  - 4 runs have far fewer commitments than bounces (11 bounces against 2 commitments, 7/2, 12/3, 13/3). Each one started with a first impact 101–159 ms late, outside the open-loop band (+92 ms). The likely cause: the bounces turn low and are mostly hidden by the 168 ms contact window, so nothing is committed and the ball dies or walks off.
  - 5 runs walk off after 1–3 bounces (0.75–1.4 s), with about one commitment per flight.
- **Approach:**
  1. Add counters to each run's summary:
     - flights that ended with no commitment;
     - commit attempts that returned without committing, by reason (too few frames, no fit);
     - commitments whose tilt was clamped at `tilt_max_deg`.
  2. `study_dropset` also writes `failed_runs.json`. For each failed run it holds the config, the bounce log, the apexes and the commitment records, which `run_episode` already returns.
  3. Re-run the nominal drop set with the unchanged controller: `.venv/bin/python -m sim.sweep dropset --n 50 --label hande-dropset-nominal-logs`. Only logging changed, so it should give 41/50 again. If it doesn't, record the new baseline and the reason before going on. Then run the 200-drop baseline that U11 and U12 are judged against: `--n 200 --label hande-dropset-nominal-n200-baseline`.
  4. Read the failed runs' logs, and record in `sim/README.md`:
     - for the late-first-impact runs: the first commitment's predicted error and the shift the rate cap allowed (`timing_err_pred_ms`, `shift_rad`), and which later flights went uncommitted and why;
     - for the quick walk-offs: the cause, for example sideways speed from the first impact, the tilt still moving at the first impact (20°/s), or the follow limit.
     These are findings, not fixes. A fix for the quick walk-offs needs its own unit.
- **Test scenarios:**
  - A flight hidden from start to end (dropout window longer than the flight) counts as uncommitted.
  - A commit attempt with fewer than `ARC_MIN` frames counts under "too few frames".
  - A drop set with one forced failure (ball released 10 cm beside the paddle) writes `failed_runs.json` holding only that run, with its bounces and commitments.
  - The same seed gives the same summary as before the change, apart from the new fields.
- **Verification:** tests pass. `sim/README.md` records the nominal re-run's pass count, the 200-drop baseline, and the counts and causes for each failed run, each with its result folder.

### U11. Retry a failed commitment, and commit without an apex event

- **Goal:** every flight that still leaves time to act gets its one commitment.
- **Requirements:** R13; KTD8. Fixes the open code-review finding "a failed commit is not retried" (`sim/README.md`, Not done / open).
- **Dependencies:** U10.
- **Gate:** build this only if U10 finds uncommitted flights in failed runs that still had time before their deadline (step 3). Otherwise record that in `sim/README.md` and skip to U12.
- **Files:** `sim/controller.py`, `sim/tests/test_controller.py`.
- **Approach:**
  1. **Retry.** A commit attempt that returns without committing re-arms on the next frame.
  2. **No apex event.** A flight with no apex event yet commits once it has `ARC_MIN` frames after the impact (past `EDGE_S`) and its fixed-g fit shows the ball falling.
  3. **Deadline.** Neither fires once the fitted impact is closer than the controller's lag + `shift_margin` + 50 ms, the shortest shift `retime` makes. A flight that reaches its deadline uncommitted counts as uncommitted (U10).
  4. Still one commitment per flight: after a success, nothing more until the next impact event.
- **Test scenarios:**
  - A flight with 4 frames at its apex event commits on the frame that brings it to 6, and only once.
  - A flight whose apex frames are all hidden commits once it has 6 falling frames.
  - Past the deadline nothing commits, and the flight counts as uncommitted.
  - A flight that commits at its apex event behaves exactly as before: the same commitment, and no second one.
  - With only stage 1 on, the output is still the open-loop stroke.
- **Verification:** run the same 200 drops as U10's baseline (same seed, so the comparison is paired; 50 drops can't resolve differences under about 10 points). Keep the change only if it passes more drops and adds no apex runaways. Otherwise revert the code and keep only the numbers in `sim/README.md`.

### U12. Stage-4 anti-windup

- **Goal:** the drift integral stops growing while the tilt sits at its clamp, so the tilt can leave the clamp as soon as the drift reverses.
- **Requirements:** R13. Fixes the open code-review finding "stage-4 integral has no anti-windup".
- **Dependencies:** U10, and U11 settled (kept or reverted).
- **Gate:** build this only if U10 counts clamped commitments in failed runs. Otherwise record that and skip to U13.
- **Files:** `sim/controller.py`, `sim/tests/test_controller.py`.
- **Approach:** at a commitment, leave `drift_sum` unchanged when the previous commitment's tilt was clamped and the new drift points the same way as the clamped tilt (conditional integration). This is the plainest form. Don't add back-calculation or any other form unless this one is shown to fail.
- **Test scenarios:**
  - 10 one-sided drifts, large enough to reach a low clamp (1°) within a few bounces: `drift_sum` stops growing once the tilt reaches the clamp.
  - After those 10 drifts, a reversed drift moves the tilt off the clamp at the next commitment.
  - With the tilt never clamped, the commitments are identical to before.
- **Verification:** the same paired 200-drop comparison as U11, plus the grip-slip study (`.venv/bin/python -m sim.sweep slip --n 50`) against `results/20261214-010238-hande-slip-tilt20`. Keep the change only if it passes more drops in either comparison and loses none in the other. Otherwise revert it and record the numbers.

### U13. Two numbers for the lab protocol: release timing and face tilt (release timing moot since 2026-12-14)

- **Goal:** tell the lab how closely a hand drop has to be timed to the stroke, and how level the face has to be after grasping.
- **Requirements:** R15, AE5; origin R22 and R24.
- **Dependencies:** U11 and U12 settled, so both studies run on the final controller.
- **Why:** in the Hand-E sensitivity study (`results/20261214-010834-hande-sensitivity-tilt20`), release phase error (+30 points) and TCP tilt bias (+22) are the two largest failure factors.
- **Files:** `sim/config.py`, `sim/world.py`, `sim/sweep.py`, `sim/tests/test_sweep.py`.
- **Approach:**
  1. Add two fields to `DropConfig`, used only when `drop.phase` is None:
     - `release_err` (s): the release comes this long after the moment that lands on the designed impact phase;
     - `cue_height` (m): compute that moment for this height instead of the drop's own height. This models a cue timed for a marked height.
  2. **Release timing** (`sim.sweep release`): the nominal drop set with each release on time plus a Gaussian error of σ 30, 60 and 100 ms, against today's uniform phase. A second variant uses a cue fixed for 25 cm, with release heights of 22–28 cm and the same σ values. That variant leaves out the low 15 cm drop (AE5), so say so next to its numbers. Use 200 drops per row, the same drops in every row apart from the timing.
  3. **Face tilt** (`sim.sweep tilt`): the nominal drop set with each drop's drawn TCP tilt bias scaled to a limit of 0, 0.25, 0.5 or 1° per axis (today: 1°). Use 200 drops per row, paired the same way. The lab threshold is the largest limit whose pass rate is within 5 points of the 0° row.
- **Test scenarios:**
  - `release_err` 0 with a perfect camera: every first impact lands within ±5 ms of the designed phase (3 drops).
  - A `release_err` of +50 ms makes the first impact about 50 ms off phase, in the direction the stroke's phase convention gives.
  - Rows of one study differ only in the studied factor: the same seeds, release points, heights and other randomized values.
  - The 0° tilt row has zero bias in every drop.
- **Verification:** both tables are in `sim/README.md` with their result folders. The face-tilt threshold and the release σ that keeps the pass rate within 5 points of an on-time release go into the origin plan (R22, R24).

### U14. Re-run, store, record

- **Goal:** results, stored parameter sets and both plans reflect the second pass.
- **Requirements:** R15, R27, R28, R30.
- **Dependencies:** U10–U13.
- **Files:** `sim/README.md`, `sim/params/`, `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`, this plan.
- **Approach:**
  1. If U11 or U12 was kept, the controller changed. Re-run:
     - the Hand-E flat grid: `.venv/bin/python -m sim.sweep grid --n 50 --grid-rcs 0 --label hande-grid-flat-n50-pass2`. It rewrites the 40 flat files in `sim/params/`, as before. Old result folders stay.
     - the tolerance study (`tolerance --n 50`) and the sensitivity study (`sensitivity --n 200`).
  2. If neither was kept, there's nothing to re-run. Record U10–U13 only.
  3. In `sim/README.md`, add a "Second pass" section with each unit's numbers and result folders. Update "Not done / open": close both review findings, whether the fix was kept or rejected, and give the numbers.
  4. In the origin plan, update the status lines under R13, R15, R22 and R24 (and R8 if the tolerance changed), and the Next pointer.
- **Test expectation:** none -- re-runs and documentation.
- **Verification:** every new number in `sim/README.md` traces to a result folder. Tests pass.

### Third pass (U15–U19, added 2026-12-14): the mirror law

The user dropped the rhythm and chose a mirror law (origin Key Decisions; origin Current Status, "late night"). This pass replaces the stroke with the mirror law. It keeps the rhythm runnable as a baseline on the same drops, re-runs the ladder, and re-derives the numbers the lab needs.

The minimal-first rule still holds. The mirror law uses the parabola fit already in the controller, with no Kalman filter, and each later stage needs a recorded failure. The rhythm ladder showed that stages 2–4 are needed against walk-offs (origin R13, ladder record). That record is evidence enough to re-add them once stage 1 has been measured alone.

The note the user pasted (2026-12-14) assumed a 15 ms delay, frames at contact and 10 mm noise. The values here are a 10–40 ms camera latency plus a servoJ lag of 10–120 ms, a 168 ms hidden window and 1.09 mm noise. Build for these values.

### U15. Mirror law, vertical only (new ladder stage 1)

- **Goal:** the paddle's height mirrors the ball's predicted height. No stroke, no clock.
- **Requirements:** R12, R14; origin AE1, AE6.
- **Dependencies:** none (the second pass is done).
- **Files:**
  - new: `sim/mirror.py`, `sim/tests/test_mirror.py`;
  - changed: `sim/config.py`, `sim/controller.py`, `sim/world.py`, `sim/tests/test_world.py`.
- **Approach:**
  1. **Strategy switch.** Add a `strategy` field to the run config: `"mirror"` is the default, and `"rhythm"` runs the second-pass controller unchanged. Add a `MirrorConfig` (α0, energy gain, α clamp, `z_nom`, assumed-lag error).
  2. **The law.** `sim/mirror.py` computes `z_cmd(t) = z_nom − α·(ẑ(t + τ_a) − z_nom)`. Here `ẑ` is the current flight's fixed-g parabola, the fit `predict_impact` already does, and `τ_a` is the assumed lag: the cell's lag plus the configured error.
     - α is `α0 + k_E·(E_ref − E)`, clamped. E is the ball's vertical energy above `z_nom` from the fit (`g·(z − z_nom) + ½·ż²`), and `E_ref` matches a 25 cm apex.
     - Start α0 near (1 − e)/(1 + e) for the assumed e_n. Find the drag allowance in sim.
     - Check the law and its energy term against Buehler, Koditschek and Kindlmann before tuning. The origin's Sources say the papers haven't been read.
  3. **Gaps.** Through the hidden window, keep evaluating the last flight's parabola up to its predicted contact. After the contact, and until the new flight has a fit, run the mirror on the rebound predicted from the impact law with the assumed e_n. Switch to the fit when one exists, blending over a few control cycles so the command doesn't step.
  4. **Start pose.** The paddle waits at the mirror's apex pose for the target height, `z_nom − α0·(apex − z_nom)`. When the first fit of the drop arrives, the mirror simply starts. If the first bounce fails often, the first fix is to ease α in over the first fall. Record that failure first.
  5. **No sideways motion** in this unit: face level, paddle at the working pose's x and y.
- **Test scenarios:**
  - With a perfect camera, zero lag, zero tilt bias and a drop on centre from 25 cm, the ball survives 10 s with the apex within 1 cm of 25 cm.
  - The commanded height equals `z_nom` when the predicted ball height (at t + τ_a) equals `z_nom`, and it is lowest at the predicted apex.
  - Energy term (AE6). With k_E = 0, a 15 cm drop's apex is still more than 2 cm below 25 cm after 5 bounces (drag gives only a weak pull). With k_E on, it is within 2 cm by bounce 5.
  - At a 40 ms lag with the matching assumed lag, the paddle's actual speed at impact is within 5% of α times the ball's speed.
  - The command never steps across the hidden window or the switch to the new fit: its speed and acceleration stay inside the command-path clamps.
  - `strategy: "rhythm"` reproduces the second-pass results exactly on the first 50 nominal drops.
- **Verification:** tests pass. Run the nominal 200-drop set on the same seeds as the 154/200 baseline, with stage 1 only. Record the result with failure modes, counting vertical failures (dead ball, apex runaway) apart from walk-offs.

### U16. Ladder stages 2–4 on the mirror law

- **Goal:** re-add following sideways, the reflection-law tilt and the integral term as failures demand (KTD8).
- **Requirements:** R13; KTD8.
- **Dependencies:** U15.
- **Files:** `sim/controller.py`, `sim/tests/test_controller.py`.
- **Approach:**
  - The stage switches and the commit logic exist. Make them run on top of the mirror. The sideways commitment stays at one per bounce, at the apex event, and the reflection normal uses the impact at `z_nom`.
  - If U15 fails mainly on walk-offs, add stages 2, 3 and 4 in order, citing U15 and the rhythm ladder record. Fix vertical failures first through stage 1's tuning (KTD8).
  - Record each stage's numbers.
- **Test scenarios:**
  - With stages 2–4 on and a perfect camera, a drop 20 mm off centre with a 1° TCP tilt survives 10 s and settles within 10 mm of centre.
  - Stage switches don't leak: with stages 2–4 off, the output equals U15's.
- **Verification:** the 200-drop nominal set per stage, against the rhythm's 154/200 on the same drops. Apply the Goal Capsule's stop rule here.

### U17. Lag error, contact and the first bounce

- **Goal:** the numbers that decide whether the mirror law works on the real arm, and how well Saturday has to measure the lag.
- **Requirements:** R14, R15, R28; origin R8, R22.
- **Dependencies:** U16.
- **Files:** `sim/config.py`, `sim/sweep.py`, `sim/tests/test_sweep.py`.
- **Approach:**
  1. **Lag-error study** (`sim.sweep lagerr`): the nominal drop set with the assumed lag off the true lag by 0, ±5, ±10 and ±20 ms, 200 paired drops per row. Add one row with the dead-time jitter raised to ±10 ms, because loop and network jitter on the Windows laptop are unmeasured (origin R17).
  2. **R8 gate.** A time offset in the predicted flight acts like a lag error, so the lag-error table gives the timing gate. Add a row with a position error in the fit (10 and 20 mm) for the position gate.
  3. **Where runs fail.** Use U10's tracing to count failures at the first bounce after a drop and at the bounce after a hidden low one.
  4. **Velocity reversal.** Report peak commanded and actual paddle acceleration around contact, and how often the acceleration clamp acts.
- **Test scenarios:**
  - Rows differ only in the studied factor.
  - A lag error of 0 reproduces U16's final nominal result.
- **Verification:** the tables are in `sim/README.md` with their result folders. The largest lag error whose pass rate stays within 5 points of the 0 ms row goes into origin R22, as the accuracy Saturday's lag measurement needs.

### U18. Grid, envelope, face tilt and stored sets

- **Goal:** R15 and R16 for the mirror law, and the lab's face-tilt threshold re-checked.
- **Requirements:** R15, R16, R27, R29; origin R22.
- **Dependencies:** U17.
- **Files:** `sim/sweep.py`, `sim/params/`, `sim/README.md`.
- **Approach:**
  1. Move the rhythm's stored sets to `sim/params/rhythm/` so the baseline stays reproducible.
  2. Run the Hand-E flat grid with the mirror law: `.venv/bin/python -m sim.sweep grid --n 50 --grid-rcs 0 --label hande-grid-flat-mirror`. Add the lag-error axis only if U17 shows that it moves pass rates by more than 5 points within ±10 ms. The run writes the mirror law's sets to `sim/params/`.
  3. Report the envelope and speeds: R16 margins over the mirror's travel, peak TCP speed and acceleration, and how often a 250 mm/s limit would bite.
  4. Re-run the face-tilt study (`sim.sweep tilt`) and the sensitivity study (`sensitivity --n 200`). The release study isn't needed, since the mirror law has no phase. The low drop (AE5) stays in the drop set.
- **Test expectation:** none beyond U15–U17 (studies and stored sets).
- **Verification:** every grid cell is reported. R15 is either met, or its failing cells are named with failure modes. No R16 violation in any passing cell.

### U19. Record

- **Goal:** `sim/README.md` and both plans reflect the mirror law.
- **Requirements:** R28, R29, R30.
- **Dependencies:** U15–U18.
- **Files:** `sim/README.md`, `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`, this plan.
- **Approach:**
  1. In `sim/README.md`:
     - add a "Third pass: mirror law" section with each unit's numbers and result folders;
     - put a one-line "history: rhythm" note at the top of each rhythm-era section;
     - update "How to run", including `strategy` and `lagerr`;
     - update "Not done / open".
  2. In the origin plan, fill in the third-pass results:
     - R8: the timing and position gates;
     - R12 and R13: the parameters and the ladder record;
     - R15: the grid result;
     - R16: the envelope and speeds;
     - R22: the lag accuracy and the face-tilt threshold;
     - a dated status entry with a Next pointer.
  3. Viewer check: the paddle mirrors the ball and the ball bounces.
- **Test expectation:** none (documentation).
- **Verification:** every new number in `sim/README.md` traces to a result folder. Tests pass.

---

## Verification Contract

| Gate | Command or check | Pass |
|---|---|---|
| Unit and integration tests | `.venv/bin/python -m pytest sim/tests` | all pass |
| Single nominal run | `.venv/bin/python -m sim.run --headless` (stage chosen by U6) | 10 s survival, apex 20–30 cm, new result folder |
| Viewer smoke check | `.venv/bin/mjpython -m sim.run --view` | window opens, paddle strokes, ball bounces (from the third pass: paddle mirrors the ball) |
| Drop set at nominal reality | U6 drop set | ≥ 95% pass, or ladder exhausted and recorded |
| Sweep | `.venv/bin/python -m sim.sweep` (full grid, KTD9) | every cell reported. R15 is met when every cell passes |
| Envelope | sweep summary envelope columns | no R16 violation in any passing cell. Peak TCP speed reported |
| Data safety | listing of `runs/`, `calib/`, `spike/` before and after | unchanged |

Second pass (U10–U14):

| Gate | Command or check | Pass |
|---|---|---|
| Tests | `.venv/bin/python -m pytest sim/tests` | all pass, including the new U10–U13 tests |
| Logging changed nothing | U10 nominal re-run, 50 drops | 41/50, as in `20261214-005844-hande-dropset-nominal-tilt20`; otherwise a new baseline with its reason recorded |
| Keep or revert U11 and U12 | paired 200-drop nominal sets (plus the slip study for U12) | kept only if more drops pass and there are no new apex runaways; otherwise the code is reverted and the numbers are kept |
| Lab-protocol numbers | U13 tables | release σ and face-tilt threshold in `sim/README.md` and the origin plan |
| Data safety | listing of `runs/`, `calib/`, `spike/` before and after | unchanged |

Third pass (U15–U19, mirror law):

| Gate | Command or check | Pass |
|---|---|---|
| Tests | `.venv/bin/python -m pytest sim/tests` | all pass, including the new U15–U17 tests |
| Rhythm baseline intact | `strategy: "rhythm"` on the first 50 nominal drops | identical to the second-pass results |
| Mirror law vs rhythm | 200-drop nominal set, same seeds as the 154/200 baseline | recorded per ladder stage. If it can't beat 154/200 after U16, record why and stop before the grid |
| Lag accuracy for Saturday | U17 lag-error table | largest error within 5 points of 0 ms, in `sim/README.md` and origin R22 |
| Grid and envelope | U18 flat grid | every cell reported, no R16 violation in a passing cell, peak TCP speed and acceleration reported |
| Data safety | listing of `runs/`, `calib/`, `spike/` before and after | unchanged |

## Definition of Done

- U1–U7 are built and tested, and their verification outcomes are recorded in `sim/README.md`.
- U8 items are either done with a result paragraph or listed as not done.
- R15 is either shown in the sweep table or its failing cells are named with failure modes and evidence.
- R28 (tolerance table) and R29 (curvature, stroke numbers, peak speeds) have values in `sim/README.md` and in the origin plan.
- Every R13 stage added has a recorded reason (failing numbers) in `sim/README.md`.
- `runs/`, `calib/` and `spike/` are unmodified. Nothing was installed outside `.venv`.
- No abandoned-attempt code remains in `sim/`: experiments that didn't pan out are deleted, and only their result lines are kept in the README.

Second pass:

- U10 is built and its failure counts and causes are recorded.
- U11 and U12 are each kept, reverted or skipped by their gate, with the numbers recorded either way.
- U13's two tables exist, and their two thresholds are in the origin plan.
- If the controller changed, the flat grid, tolerance and sensitivity studies are re-run and `sim/params/` is regenerated.
- The same data-safety and no-abandoned-code rules as the first pass apply.

Third pass:

- U15–U17 are built and tested. The mirror law's ladder record, lag-error table and contact report are in `sim/README.md`.
- U18 ran unless U16's stop rule fired. If it fired, the reason is recorded, along with a recommendation on the fallback.
- The rhythm stays runnable as a baseline, and its stored sets are kept under `sim/params/rhythm/`.
- The origin plan carries the third-pass numbers (R8, R12, R13, R15, R16, R22) and a dated status entry.
- The same data-safety and no-abandoned-code rules apply.

---

## Sources

- Origin plan: `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md` (R7–R9 status, R12–R16, Rapp 2011 notes).
- `ARM.md` §7.2 (servoJ parameters), §9 (safety tolerances, 250 mm/s hand-guiding note), §10 (what MuJoCo does not reproduce), §12 rule 9 (envelope).
- Existing code: `spike/sim_follow.py` (scene, IK pattern), `spike/replay_mujoco.py` (drag, release launch), `spike/events.py` (event contract), `spike/r8_predict.py` (predictors), `spike/sim_pick.py` (gravity sag note).
- Session checks (2026-12-13, scratch scripts, not kept):
  - time-constant `solref (0.003, 0.06)` gave e = 4.7–35;
  - direct form −1e5/−32 gave e ≈ 0.85 at every step size;
  - a kinematic or mocap paddle transfers velocity correctly;
  - MuJoCo ran at ~180k steps/s on this model;
  - 1-D stroke capture rates were as in KTD6.
- Mirror law (2026-12-14):
  - Buehler, Koditschek and Kindlmann's paddle-juggling law with its energy term (early 1990s). Not read in this project yet, so U15 checks it against the original.
  - The user's pasted note of 2026-12-14 describes the law, the energy-scaled α, and lateral and tilt targets frozen about 35 ms before contact. It assumes a 15 ms delay.
- Hexa-Bouncer's scheduled strike, the fallback: `~/localdev/Hexa-Bouncer/Unity/MachineSimulator/Assets/MachineSimulator/Controlling/Controller.cs:78-81` (profiles) and `:127` (trigger at half the strike time plus 15 ms).
- Stability window: Holmes, J. Sound Vib. 84(2) 1982; Ronsse & Sternad, J. Motor Behavior 42(6) 2010, Eq. 3 (https://pmc.ncbi.nlm.nih.gov/articles/PMC3498056/); Schaal & Atkeson, ICRA 1993 (http://www.cs.cmu.edu/~cga/papers/schaal-ICRA93.pdf); −g/2 strike in Fontana, Reist & D'Andrea, ECC 2013.
- servoJ lag: UR Client Library issue 86 (~34 ms at lookahead 0.03 s, gain 1200; RTDE round trip 4–6 ms); Andersen, DTU report (124–170 ms, old firmware, lookahead 0.1 s); UR servoj article (gain as P-term, lookahead as velocity projection).
- Reist & D'Andrea, IEEE T-RO 28(6) 2012: concave paddle and acceleration at impact as design parameters. The paper is paywalled, so curvature values are unconfirmed.
- MuJoCo contact: direct-form `solref` recommended for bouncing and system identification (MuJoCo modeling docs); restitution doesn't map one-to-one to `solref` (MuJoCo discussion 2081).
- Outside draft "Steps 3–4" (pasted by the user, reviewed 2026-12-14, not adopted). It proposed `kalman_filter.py`, `sim_juggler.py`, `eval_noise_sweep.py`, `stereo_bridge.py` and `hitl_juggler.py`, built on files this repo doesn't have (`sim_env.py`, `diff_ik.py`). Reasons it wasn't adopted: **Its mirror law was adopted later the same day (user, 2026-12-14) as the controller (U15), without the rest of the draft.** Its reasons below still apply to everything else: the contact setting, the lag-free arm, the Kalman filter, bounce detection that needs frames at contact, and the latency measurement.
  - It uses MuJoCo contact `solref (0.003, 0.06)`, the setting that gained energy here (e = 4.7–35).
  - Its controller is an energy-modulated mirror law (a non-goal) on an arm with no command-path lag. KTD2 rejects that arm.
  - It justifies a 6-state Kalman filter by 10 mm stereo noise. The measured noise is 1.09 mm. In the first sensitivity study, camera noise and latency within the swept ranges changed failure rates by 4 points or less; with the gripper, every factor outside the top four stayed within 7.
  - Its bounce detection needs frames at contact, which are hidden for 104–168 ms.
  - It scores one trial per condition, and its targets (30 s, < 15 mm at 150 ms) aren't this plan's.
  - Its "latency" is receive time minus a stamp that `spike/track3d.py` takes when `cap.read()` returns, so it would miss glass-to-glass latency.

  Kept as origin R17 design notes: tracker and 500 Hz loop in separate processes, an outlier gate, and a return to a park pose when the track goes stale.
