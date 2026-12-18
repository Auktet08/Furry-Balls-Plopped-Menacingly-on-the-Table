---
title: UR10e Ping-Pong Bouncer, Home to Lab - Plan
type: feat
date: 2026-12-12
topic: ur5e-bouncer-home-to-lab
artifact_contract: ce-unified-plan/v1
product_contract_source: ce-brainstorm
execution: code
---

# UR10e Ping-Pong Bouncer, Home to Lab - Plan

> **Superseded (2026-12-18).** Written for the UR arms; the cell uses a UFACTORY Lite 6. The current plan is
> `docs/plans/2026-12-18-0020-feat-lite6-cell-plan.md`. Kept as history: its camera and tracking findings still hold.

## Goal Capsule

- **Objective:** During one lab weekend, the shared UR10e keeps a hand-dropped ping-pong ball bouncing on its paddle for at least 10 seconds with no human contact. Two world-fixed Arducam B0332 cameras guide it, and the run is logged and filmed.
- **Means:** Prove everything that does not need the arm at home over 2–4 weeks (cameras, tracking, ball physics, MuJoCo, URSim). Then run the weekend from a fixed script.
- **Product authority:** The user owns this project and its scope. The lab owner controls the arm's software version, safety configuration, network and installed URCaps (`ARM.md` §2, §12 rule 2).
- **Open blockers:** The lab arm's software version and settings are unknown until the lab owner answers R20. That blocks the URSim rehearsal (R18), not planning. Whether the Windows laptop is x86-64 is unconfirmed (see Dependencies / Assumptions).
- **Plan stability:** Expect this plan to change as home results come in. Revise it in place.
- **The arm is a UR10e (user, 2026-12-14).** The plan was written for a UR5e; the file name and the `ur5e-bouncer` directory keep that name. Arm facts are now the UR10e's (`ARM.md`), and the sim runs the UR10e. Status entries before 2026-12-14 06:45 describe UR5e sim results.

---

## Current Status (updated 2026-12-12, end of the Mac session)

### 2026-12-14 (06:45): the lab arm is a UR10e; docs rewritten and the sim re-run on it

The user said the lab arm is a UR10e, not a UR5e. Done after the sim plan's runs finished:
- **Docs:** `ARM.md` rewritten from the UR10e manual (PolyScope 5.26 and X 10.15), datasheet and UR's ROS
  description, all saved in `docs/manuals/`. Changed facts: payload 12.5 kg (10 kg on arms built before May
  2021: ask), reach 1300 mm, **base and shoulder 120 °/s** (elbow and wrists 180 °/s), 33.3 kg arm, repeatability
  ±0.05 mm, new DH and stopping data. `CAMERAS.md`, `sim/README.md`, the sim plan, the path-check plan and the
  lab-owner request now say UR10e.
- **Sim:** the Menagerie UR10e with its flange at UR's d6 (116.55 mm; Menagerie's site sits at the UR5e's
  100 mm), per-joint speed clamps, and a new working pose, face at (0, 1.15, 0.30) m (the UR5e's 0.85 m folds the
  UR10e's elbow to 134°). Earlier UR5e runs still repeat exactly. Results: `sim/README.md`, "UR10e: the lab arm".
  - Nominal 200 drops: **200/200** (UR5e 197/200; rhythm baseline 166/200, UR5e 154/200).
  - Grid: **24/40 cells ≥ 95%** (UR5e 18/40), mean 94.8%; lag 20–100 ms with e_n 0.85–0.92: 17/18, mean 99.1%.
  - Assumed lag may be off by ±20 ms (every row 200/200); jitter ±10 ms 92%; face tilt ≥ 1°.
  - Peak joint speeds at nominal: shoulder 73 °/s, wrist 1 88 °/s: the 120 °/s limit isn't reached.
  - **But the result rests on the placeholder joint acceleration clamp (40 rad/s²):** at 20 rad/s² the nominal set
    drops to 162/200, at 10 to 8/200. The mirror asks for about 10–16 rad/s² most of the time and 30–60 rad/s²
    in short peaks. **Measuring the UR10e's servoJ acceleration is now as important as the lag (R23).**
  - Live replay (R17) on the UR10e: ghost paddle timing p10–p90 −12…0 ms (UR5e −33…+28); handoff the same as
    before (the drop-like fall passes, thrown balls walk off).
- **Not changed:** `spike/` (path-check demo, replay scripts) still loads the UR5e model; the demo was running in
  another session.

**Next:** unchanged from below, plus: ask the lab owner for the arm's serial number (payload variant) and its
mounting (the UR10e working pose keeps wrist 1 only about 5.5 cm above the base's plane); add joint acceleration
to Saturday's servoJ measurement (R22–R23).

### 2026-12-14 (morning, autonomous while the user slept): outside suggestions sorted, home work picked

The user asked, before sleeping, to check this plan for what can be done now, with a pasted list of suggestions
(live cameras into MuJoCo in "ghost" and "handoff" modes, a `ur_rtde` backend, rig and lab checklists, a tethered
ball). Each item, against this plan (adopt now / add when X fails / skip):

| Suggestion | Verdict | Where |
|---|---|---|
| Live tracker → MuJoCo, "ghost" (sim paddle answers a real ball, scored where the ball crosses the face height) | **Adopt now** | R17 |
| "Handoff" (the sim ball takes over from the real ball's fitted state, so the controller runs on) | **Adopt now** | R17 |
| Lift a ball 20 cm first and check z rises 0.20 m | **Adopt now** (cheap axis and scale check) | R17 |
| Score against "latency < 12 ms, miss < 15–20 mm" | Use this plan's gate instead: impact time ±10 ms, position 20 mm (R8). The latency is measured and added to the look-ahead, not held under a number | R8, R17 |
| `pyzmq` | **Skip**: Python's UDP socket does it with no new dependency (R17 design notes) | R17 |
| A Kalman filter's live (pos, vel) | **Skip**: there is none; the fixed-g fit is the predictor (R7) | — |
| Hold at the working pose when packets stall > 200 ms | **Adopt**, at 250 ms: the camera loses the ball for up to 168 ms at every contact, and `spike/events.py` already forgets a track after 250 ms | R17, R18 |
| `ur_rtde` backend with `servoL` (lookahead 0.03–0.05 s, gain 300–500) | **Adapt**: keep `servoJ` (`ARM.md` §7.2). The controller's own IK checks the envelope (R16), and the sim's lag model is per joint; `servoL` hands IK to the arm. Lookahead and gain are measured on Saturday (R22), starting from lookahead ≥ 0.03 s | R18, R22 |
| Guards: workspace box, tilt clamp, per-tick step cap, `servoStop()` on Ctrl+C | **Adopt** in the backend. The tilt clamp (6°) and the watchdog/`servoStop` rule (`ARM.md` §12 rule 4) already exist | R18 |
| Backend written now | **Add when R20 answers** (software version and limits). Until then it can't run anywhere: URSim needs the lab's version. Tonight's live runner hands joint targets to a sim arm, so the backend is a swap later | R18 |
| URSim in Docker on this Mac (Rosetta) | **Option, user's call**: needs Docker Desktop (a system-wide install) and the lab's version. Emulated timing means nothing; it can check connecting and the rotation-vector conversion only. The Windows laptop is the plan (`ARM.md` §10) | R18 |
| Bare-wood paddle, no rubber | **Add when R11 measures e_n ≤ 0.80** on the standard paddle (the sim's weak cells). The face must stay dark (tape or paint) | R10, R11 |
| 45° or 90° offset bracket | **Skip**: the gripper holds the handle; nothing bolts to the flange (Key Decisions) | — |
| Separate USB3 root controllers for the two cameras | **Adopt** as an R1/R2 check on Windows (Hexa-Bouncer stalled on a shared bus) | R1, R2 |
| Re-calibrate at 1280×800 on a lab PC, replacing a "macOS 640×480" calibration | **Skip as written**: the calibrations are already 1280×800, and the Windows laptop goes to the lab. Re-calibrate there only if the quick checks (gravity, static ball) fail after transport | R5, R22 |
| PolyScope: Remote Control on, Fieldbus off | **Ask, never change** (`ARM.md` §12 rule 2): added to the lab-owner request. Fieldbus use matters for RTDE's registers (`ARM.md` §7.1) | R20 |
| Camera-to-base from 4 board corners | **Adapt**: more than 4 points spread over the bounce volume, with the fit residual reported (R19 note) | R19 |
| Check a ball at 2–3 spots against the TCP within 3 mm | **Adopt, at 5 mm** (the calibration error the sim already passes with) | R19, R22 |
| Check the TCP: turn about it and the face centre stays put | **Adopt** (jog orientation in the Move tab) | R22 |
| Tethered ball on fishing line before free drops | **Skip**: a still or swinging ball never makes a free-fall arc, so the mirror's fixed-g fit would predict falls that don't come. Instead, drops beside the paddle (follow off, 15 cm to the side): the paddle mirrors a real fall and nothing touches it | R24 |
| First bounce flat, then Stage 4 learns the tilt | Already the default (`level_first`, stage 4) | R13 |
| Tune α for a 35 cm bounce | **Skip**: the target stays 20–30 cm (high bounces leave camB's view and amplify launch error) | Success Criteria |

**Done tonight (no hardware, no user):**
- The sim third pass's code review: ready with fixes, all four confirmed findings fixed (`sim/README.md`, section 7).
- **Lab-owner request drafted: `docs/lab-owner-request.md`** (R20–R21; not sent). It asks for the software version,
  Remote Control, services, fieldbus use, the safety limits (the tool speed limit first), network, the Hand-E
  questions including its emergency auto-release, and room for the rig.
- **R8 on every recorded take, against the mirror law: passed** (details under R8). Real predictions are 4 ms
  early because the tracker's arcs fit g ≈ 9.45; it costs about half a point and Saturday's "round the lag down"
  covers it.
- **R17 live pipeline built and run on a recorded take** (details under R17; `sim/live.py`, `sim/live_send.py`).
  The 500 Hz loop computes a tick in 0.3 ms. In ghost mode the paddle's timing error equals the prediction's on
  every fall whose real contact was at the contact height (21 of 25 within 1 ms). **New finding:** real frames
  step the mirror's command at refits (up to 15.6 mm in one tick, against ≤ 1.9 mm on the sim's camera), and the
  command path saturates on a third of the ticks. Blending refits in, as takeovers already are, removes 91% of
  that and costs nothing in the sim (98.5% → 98.5%). Measured, not adopted: it changes every mirror result.
- **Your call:** (1) adopt the refit blend (two lines in `sim/mirror.py`, `sim/README.md` "Live pipeline");
  (2) the live test at home with cameras (R17, steps below); (3) send the lab-owner request.

### 2026-12-14 (early morning): sim third pass done, the mirror law works

Sim plan U15–U19 (`docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`); every number and its result
folder in `sim/README.md`, "Third pass: mirror law". The mirror law is now the sim's default controller; the
rhythm stays runnable as a baseline and still reproduces its recorded runs.

- **Nominal 200 drops (Hand-E, flat, lag 40 ms, e_n 0.85): 197/200 (98.5%)**, against the rhythm's 154/200 on the
  same drops. Stages 1–4 (mirror, follow, tilt, integral); stage 5 has no stroke to act on.
- **Two fixes the law needed, each after a recorded failure:** a hold and smooth rejoin at the contact (the plain
  reversal made the arm meet the ball slow or moving down), and an α ease-in over the first fall (the paddle
  jumped onto the mirror path).
- **One change from the outside analysis the user pasted mid-pass:** the first commitment after a drop keeps the
  face level, because 4 frames of a hand drop can't measure its sideways speed. That took stages 1–4 from 182/200
  to 197/200 and removed the quick walk-offs. The analysis's other steps (centring term, wider follow, Kalman
  weighting) were not built; the centring term is next if edge settling starts costing runs.
- **Grid (R15):** 18/40 flat cells at ≥ 95%; 17/18 at lag 20–100 ms with e_n 0.85–0.92. Weak: e_n ≤ 0.80, lag
  10 ms and 120 ms.
- **For Saturday (R22):** the assumed lag may be 20 ms short to 10 ms long, so round the measurement down; measure
  the loop's jitter too (±10 ms of it drops the nominal set to 81.5%). The face may be off level by up to 1° per
  axis (was 0.5°).
- **Gates (R8):** impact time within ±10 ms, position within 20 mm.
- **Speeds (R16):** no envelope violation; nominal peak TCP speed per run median 0.45 m/s. A 250 mm/s limit would
  bite in nearly every run, so the lab's real limit (R20) now decides whether the trims need a speed cap.

**Next (suggested order):** send the lab-owner request (R20–R21, overdue), asking for the TCP speed limit in
particular; R11 restitution on the held paddle (if e_n ≥ 0.85, the weak low-e_n cells don't apply); R10 mock-grip
tilt test (target now 1°); R8 on more takes against ±10 ms / 20 mm; R2 on Windows, including glass-to-glass
latency; R17 with the mirror law (live `track3d.py` into `sim/controller.py` and `sim/mirror.py`), measuring loop
jitter. The timed-release decision is moot.

### 2026-12-14 (late night): rhythm strategy dropped, mirror law adopted (user)

**Decisions (user, 2026-12-14):**
- "we are ditching the rhythm strategy". The paddle no longer runs a steady stroke on its own clock.
- "i think that mirror law makes sense for this scenario". The paddle's height mirrors the ball's height:
  `z_paddle = z_nom − α·(z_ball − z_nom)`. While the ball rises the paddle sinks, at the apex it is lowest, and
  while the ball falls it rises, so the two meet at `z_nom` with the paddle moving up. Timing comes from the ball,
  not from a clock or a schedule. α is adjusted from the ball's energy, so a weak bounce gets a firmer hit.
- Updated in place: Key Decisions, R8, R9, R12, R13, R15, R16, R18, R22, R24, AE1, AE6 (new), Success
  Criteria, Scope Boundaries, Outstanding Questions, Sources. The sim plan marks its rhythm parts superseded and adds a third
  pass for the mirror law.

**Why the rhythm went:**
- Every working reference reacts to the ball instead of running a clock.
  - Rapp 2011 strikes once per bounce. Each strike starts a pre-measured delay `T0` before the predicted impact
    (98 of 100 throws kept up; endurance runs of 43–55 min).
  - Hexa-Bouncer's plate rests. Every frame it computes the time to impact, and it fires a fixed up-and-down
    strike once that time drops below half the strike's duration plus 15 ms (`Controlling/Controller.cs:127`).
- The rhythm was chosen because the arm's lag can only be measured during the weekend. That reason is weak.
  R22 already measures the lag on Saturday (`target_q` vs `actual_q`, a few minutes with no ball), and
  `sim/command_path.fit_from_log` recovers a 50 ms lag within ±2 ms on synthetic logs.
- In sim, 35 of the 46 drop-set failures began with the drop landing off the running stroke's phase. The mirror
  law has no phase of its own to miss, so the timed-release question in the entry below is moot.

**Why the mirror law, and what it must handle here.** It needs no strike schedule and adapts to any bounce height.
An error in the assumed lag changes the hit's strength a little; it does not make the paddle miss. The note the user
pasted assumed conditions this project doesn't have, so the sim's third pass has to cover these points:
- **Lag.** The total delay is the camera's 10–40 ms plus the servoJ lag (about 34 ms at the best settings found,
  swept 10–120 ms), not 15 ms. Without compensation, the paddle copies the ball's speed from one lag earlier. At
  70 ms that is about 30% too slow at impact (1.5 m/s instead of 2.2 m/s). So the mirror runs on the ball's
  predicted height one assumed lag ahead, and it still depends on Saturday's lag measurement. With that
  look-ahead, each 10 ms of lag error changes the paddle's impact speed by about α·g·10 ms ≈ 1 cm/s, about 5% of
  the ~0.22 m/s needed, and the energy term should absorb it over a few bounces.
- **Hidden frames.** The camera loses the ball for up to 168 ms around contact. So the mirror runs on the
  fitted parabola (the existing fixed-g fit), not on raw frames.
- **The energy term is required.** With a fixed α, each impact multiplies the ball's speed by e + (1+e)·α.
  Only drag pulls the bounce height back toward the target after an error, and it pulls weakly.
- **No Kalman filter yet.** The pasted note's filter assumed 10 mm stereo noise. The measured noise is 1.09 mm,
  and the existing fit stays until a recorded failure points at it.
- **Velocity reversal at contact.** The paddle goes from about 0.2 m/s up to following the rising ball down, a
  step of about 0.4 m/s. The command path and the Hand-E acceleration limits smooth it; check that this doesn't
  cost the next bounce.
- **It moves the whole flight**, about α·h ≈ 2.5 cm for a 25 cm apex. Rapp and Hexa-Bouncer rest between hits
  instead. This goes against the earlier idea that the paddle should wait until the ball is ready.
- **First fall after a drop.** When the tracker first sees the ball falling, the paddle should already be partway
  down its mirror path and moving up. How the paddle eases into the mirror path from rest is open.

**What carries over:**
- The whole sim: MuJoCo arm, command-path model, camera model, `spike/events.py` events, drop set, sweep and
  failure logs.
- From R13's ladder: following the ball sideways, the reflection-law tilt, the integral term on drift, and one
  commitment per bounce for the sideways trims.
- The Hand-E envelope and grip work (R16), the 0.5° face-tilt threshold (R22) and the R8 timing gate. These were
  measured under the rhythm, so the third pass re-checks them.

**What no longer applies:** the stroke numbers (2.215 Hz, 29.7 mm), the open-loop timing band, the timed-release
results (R24), and ladder stages 1 and 5. The rhythm's 77% on the 200-drop baseline stays as the number the mirror
law is compared against.

**Fallback if the mirror law fails in sim:** Rapp's and Hexa-Bouncer's scheduled strike. The paddle rests, and
one strike starts the assumed lag plus the strike's rise time before the predicted impact.

**Next:** the user reruns the sim session on the sim plan's third pass. The rest of the night entry's Next list
stands, except the timed-release decision.

### 2026-12-14 (night): sim second pass done

Sim plan U10–U14; details in `sim/README.md`, section "Second pass". The controller is unchanged.
- **Why drop-set runs fail** (200-drop baseline, 154/200 = 77%):
  - 35 of the 46 failures start with a first impact 62–211 ms off phase. The first fall leaves too little time to
    retime (often only a 32 ms shift). The first bounce comes out low, and the next low bounces are hidden by
    the 168 ms contact window, so they get no commitment.
  - The other 11 are quick walk-offs after an on-time first impact. The first commitment tilts the face by a
    median 0.83° from only 4 noisy frames, although a hand-dropped ball has no sideways speed.
- **The two review findings are closed; neither fix is kept:**
  - The commit retry (plus a commitment for flights with no apex event) was built, scored 154/200 (no
    change), and was reverted. No commit attempt ever failed in a failed run.
  - Anti-windup was not built, because the tilt never reached its 6° clamp, not even in the grip-slip study.
- **Two lab-protocol numbers** (R22, R24):
  - **Release timing.** A drop timed to the stroke lifts the nominal drop set from 77% to 92% when on time, and
    to 89.5% with a release-time sd of 60 ms (the tolerance). A cue timed for 25 cm, with drops from 22–28 cm,
    gives 96.5%, but it leaves out the low drop.
  - **Face tilt.** Up to 0.5° per axis passes as well as a level face (83%); 1° loses 6 points to walk-offs.
  - The two were measured separately, not together.
- **Your decisions:**
  - whether the lab adopts a timed release, which changes "a ball dropped by hand onto the running stroke";
  - whether to try the next candidate fixes: no tilt at the first impact after a drop, and a gap rule in
    `spike/events.py`, which forgets the track after a 250 ms gap so the flight after a hidden low bounce gets
    no events.
- **Next (suggested order):** decide on the timed release; send the lab-owner request (R20–R21, overdue); R10
  mock-grip tilt test (target 0.5°) and R11 restitution and drag on the held paddle, then the flat sweep at the
  measured values; R8 on more takes against ±10 ms; R2 on Windows, including glass-to-glass latency; R17.

### 2026-12-14 (later): outside draft reviewed, sim second pass planned

- **Outside draft "Steps 3–4": reviewed, not adopted.** It proposed:
  - a 6-state Kalman filter (gravity + drag, with a bounce reset);
  - an energy-modulated mirror-law controller;
  - a live ZMQ hand-off from the cameras into MuJoCo.

  It was written against files this repo doesn't have. The main reasons it wasn't adopted:
  - it assumes 10 mm stereo noise, against 1.09 mm measured;
  - in the sim, camera noise and latency within the swept ranges change failure rates by 4 points or less;
  - contact frames are hidden for 104–168 ms, so its bounce detection can't work;
  - its arm has no command-path lag.

  Full reasons are in the sim plan's Sources. Three of its live-pipeline ideas are kept as R17 design notes.
- **Sim second pass, ready to run** (sim plan `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`, U10–U14):
  - log why drop-set runs fail. The stored summaries already show two groups: late first impacts followed by uncommitted low bounces, and quick walk-offs;
  - fix the two open code-review findings (retry a failed commitment, stage-4 anti-windup), only where the logs point at them, and keep each fix only if it beats the baseline;
  - measure how closely a hand drop has to be timed to the stroke, and how level the face has to be after grasping;
  - re-run and record.
- **Next (suggested order):** the sim second pass; send the lab-owner request (R20–R21, overdue); R10 mock-grip tilt test and R11 restitution and drag on the held paddle, then the flat sweep at the measured values; R8 on more takes against ±10 ms; R2 on Windows, including glass-to-glass latency (see R2); R17.

### 2026-12-14: a standard flat paddle, held in the lab's two-finger gripper (user)

- **Change:** the paddle is a **standard flat ping-pong paddle**, not a concave one built at home. The lab arm keeps its **two-finger gripper**, which holds the paddle by its handle. There is no flange adapter.
- **What it changes:**
  - **Flat face.** The sim's curvature advice is moot. The flat cells of the 50-drop sweep are the relevant ones: mean 72% (best 90%; 80% at lag 40 ms, e_n 0.85), against ~82% for curved faces. Walk-off is the main flat-paddle failure (126 per 1000 runs vs 46 curved), so the sideways stages (2–4) carry more weight. On Saturday, look up parameters with `--rc 0` (flat).
  - **TCP and orientation.** The face sits beyond the fingers by about the handle length plus half the blade, roughly 0.25–0.35 m from the flange with the gripper. Its normal is likely across the tool axis, not along it. The sim's working pose, envelope margins and tilt axes were computed for a paddle face-up on the flange, so they must be redone.
  - **Grip slip.** Two fingers hold by friction. The weakest direction is rotation about the line through both fingers. Choose the grasp so that this axis is the face normal: the paddle can then only turn in its own plane (yaw), and the face stays level. A 1° face tilt adds ~8 cm/s of sideways ball speed per bounce (R13), and TCP tilt is already a top failure factor in the sim (R15).
  - **Repeatability.** Each grasp can seat the paddle differently, so the face tilt is measured after every grasp.
  - **Restitution.** The paddle's sponge rubber, plus the rubber finger pads, set e_n and e_t. R11 measures them with the paddle held the same way.
  - **Payload, gripper control and safety** become lab-owner questions (R20).
- Edited in place: Summary, Key Decisions, Home vs Lab, R10–R13, R15, R16, R20, R22, Assumptions, Deferred to Planning, Next.
- **Gripper is a Robotiq Hand-E; the handle is assumed straight (user, 2026-12-14). Sim redone for it** (`sim/README.md`, section "Gripper-held standard paddle"):
  - **Hand-E** (its UR manual, 2024-04-02): TCP 157 mm from the flange, 1.07 kg; fingers close along the gripper's X with 50 mm of stroke and 20–185 N of force; a power-off brake keeps the grip; finger moment limits 2.0–3.74 N·m.
  - **Working pose:** face at (0, 0.85, 0.30) m, handle pointing straight away from the base; the face sits 296 mm out along the tool axis. Margins: elbow 34°, wrist 2 47°, reach 0.23 m, inner cylinder 0.20 m. The gripper stays 7.7 cm clear of the ball's space above the face.
  - **One controller change:** tilt trims slowed from 100 to 20°/s. Each tilt now swings the gripper too, and the old speed drove joints into their limits (35/50 → 41/50).
  - **Results match the flange version on a flat face:** 41/50 nominal; same 25 grid cells 72.6% vs 72.2%; R8 target unchanged at ±10 ms. Below 30 ms of lag the placeholder acceleration clamp now bites more (apex runaways), so R23's servoJ measurement matters more.
  - **Grip:** the paddle's weight and motion put at most 1.1 N·m on the grip at nominal settings; impacts add an estimated 0.3–1 N·m for a few ms. Slip is tolerated up to about 1° of accumulated face tilt (0.05° per bounce: 78% pass) and fails beyond 2° (0.1° per bounce: 48%). Face tilt from the grasp now matters about twice as much as on the flange.
  - **Payload:** about 1.24 kg, centre of mass ~86 mm out along the tool axis.

### Overnight 2026-12-13/14 (MacBook, autonomous): bounce simulation built (R11–R16)

- **Built:** `sim/` (plan `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`; explanations, commands and every number with its result folder in `sim/README.md`). UR5e driven through a servoJ-like command-path model, analytic impact law, simulated camera stream through `spike/events.py`, staged controller, grid sweep, stored parameter sets (`sim/params/`), lookup for Saturday. 59 tests pass.
- **Controller:** all five R13 stages were needed, added in order after recorded failures (stages 1–3 walk off, 4 leaves dead balls). At nominal reality (lag 40 ms, e_n 0.85, flat, randomized drops) 41/50 drops keep bouncing 10 s with the apex in 20–30 cm.
- **R15 not met:** no sweep cell reaches 95% once tested with 50 drops (best 94%; 11/160 looked like passes at 20 drops but were noise); 70–83% is typical at 30–100 ms lag. Failing regions and why: `sim/README.md` section 7.
- **Numbers for other stages:** R8 gate (impact time ±10 ms at ~17 frames / ~195 ms before impact), stroke 2.215 Hz × 29.7 mm (peak 0.41 m/s), timing band −150 … +92 ms. The sim's curvature advice (Rc 1.0–2.0 m) is superseded: the paddle is standard and flat (2026-12-14 section above). See R8, R12–R16 below.
- **Next:** the user reviews `sim/README.md` (decisions taken while away, the stage-4 reading, the 95% gap); ask the lab owner the gripper questions (R20) with the rest of the request; R8 against the ±10 ms gate; R10 choose the paddle and grasp, and test the grasp in a mock grip; redo the sim's working pose and envelope with the gripper and handle offset, and add a slowly drifting face tilt (grip slip) to the sweep (R16); R11 restitution and drag on the held paddle, then re-run the flat-paddle sweep at the measured values.

### End of the 2026-12-13 session (MacBook): start here

- **Done today:** R5 calibration (gate passed) and desk frame; R7 live 3D tracker (`spike/track3d.py`, per-launch delay lock with a "redo calibration" button, ±1-frame alias); **R9 bounce events** (`spike/events.py`: impact time/position/v_in/v_out/period/drift, apex time/height/sideways speed, release state; fixes on 2026-12-13: fixed-gravity impact fit, hidden-contact crossing search, `ARC_GAP` 0.25 s); video recording (`--video`); side-by-side renders (`spike/render_take.py`) and MuJoCo replay next to the UR5e (`spike/replay_mujoco.py`), both with air drag (Cd 0.47).
- **Best data:** final taped-racket take `runs/20261213-191657-track3d-paddle-taped` (58 s, 122 impacts, 3.5% rejected) with `side_by_side_final.mp4` and `side_by_side_final_release-launch.mp4`. The user will present these takes: keep everything in `runs/` (copy the video takes somewhere safe; they aren't backed up).
- **Findings to carry:** a dark paddle face is required (white racket markings caused 53% rejection at contact; taped: 5%); the impact launch is off when the paddle carries the ball (racket or hand), so commit after release; high bounces (40–60 cm) leave camB's view and amplify launch-speed error, so keep the apex at the planned 20–30 cm; air drag is ~5 mm at the apex.
- **Open tracker issue:** frames are stamped up to one frame late in stretches (warped every-other arc, alias in use on ~40–50% of frames). Not caused by detection on the reader thread (tried and reverted). Fix if R8 needs it: capture timestamps from AVFoundation (option (a)).
- **Next, in order:** R8 accuracy gate (prediction error vs frames seen, Rapp Fig. 6; data in `runs/`); R10–R11 paddle and grasp, and physics (standard flat paddle held by the lab gripper, restitution and drag measured on it, dark face); R12–R16 controller in MuJoCo (stroke, staged trims, command-path model, sweep); R17–R19 live pipeline on Windows and URSim rehearsal; send the lab-owner request (R20–R21, overdue for week 1). Windows items still open: R1 on Windows, camera order there, R2–R4 characterization.
- Details for everything above: `docs/plans/anipose-setup.md` (sections from "Tracker, first version" to "Taped racket, final takes").

- **Machines:** only the MacBook was available on 2026-12-12. The Windows laptop is available from 2026-12-13.
- **Tonight's goal, a simulation driven by the real cameras: met** with the object-pick sim below. The bounce work has not started.

### Done on the Mac (2026-12-12)

- **Cameras on the bar.**
  - Both B0332s are mounted on the rod, both upside down.
  - They stream together at about 117–121 fps at 1280×800 through one Anker USB-C hub, with a few late frames (`CAMERAS.md` §4).
  - This is a provisional step 1 (R1). The gate names the Windows laptop.
- **Camera tooling (`spike/`):**
  - `cams.py` turns every frame upright (`ROTATE_180`) and orders the cameras camA, camB by macOS USB ID (`CAM_A_UID`, `CAM_B_UID`; `CAMERAS.md` §6).
  - `cam_check.py` shows both cameras live, with frame rate, the frame size actually delivered and a focus score that holds its best value.
- **Object pick, done before the bounce sim (user's choice).**
  - `can_detect.py` finds a stationary upright cylinder by background difference in both cameras and triangulates it.
  - `sim_pick.py` places the object in MuJoCo at that position and picks it with a generic sim-only two-finger gripper. The gripper is sized to the object, and the arm's gravity sag is compensated.
  - Tested in sim: cans and jars from 6.6 to 13 cm wide and up to 1 kg, at seven positions within reach. Out-of-reach targets are refused.
  - **Real result:** with a Classico 24 oz jar (17.3 × 8.1 cm as recorded then; the user measured it at about 6.5 in, 16.5 cm, tall on 2026-12-13; about 1 m from the bar), the real cameras found it and the sim arm picked it up twice, at two jar positions.
  - The scale came from the rough 1 m distance (`--ref-distance`), not from a measurement. Accuracy has not been checked against a tape.
  - Not a plan gate. The real arm holds the paddle in the lab's two-finger gripper (R10); this pick demo does not test that grasp.
- **Commands** for all of the above are in `spike/README.md`.
- **Side demo, path check (2026-12-14, not a plan gate).** `spike/path_check.py` plans the jar pick, checks every pose against obstacles in MuJoCo with a 2 cm clearance, and then picks or rejects. In sim: jar only, accepted and picked; boxes beside the jar, accepted with 11 cm clearance; a box in the way, rejected, and run anyway it hits the box. Camera stage (recalibrate, detect all objects on the table, live scene) waits until the cameras are set up again. Commands are in `spike/README.md` "Path check demo".
  - **Update, end of 2026-12-14:** the sim now picks, lifts and turns 90°, and accepts or rejects. Cameras recalibrated (`calib/20261214-024922`). Live object detection reads objects too small and too short, so the tall-object rejection hasn't worked live yet. State, all issues and next steps: `docs/plans/2026-12-14-0120-feat-path-check-demo-plan.md`.

### Open issues carried into 2026-12-13

- **Left/right on Windows is not handled yet.** `cams.find_arducams()` reads camera IDs only on macOS. On Windows it falls back to indexes [0, 1] with no ID matching, so the order has to be checked there and the code extended.
- **Left/right on the Mac: confirmed correct (2026-12-13).** The user confirmed that, facing the cameras, index 1 is on the left and index 0 on the right. Seen from behind the bar, index 0 is left, which matches `cams.py` (`CAMERAS.md` §6).
  - So the jar run's many negative-disparity warnings were not a swapped pair. Likely causes:
    - The masks picked up different things in the two cameras (the jar's measured size of 19.9 × 14.9 cm, against a real 17.3 × 8.1 cm, points to a shadow or a hand).
    - The cameras point outward from each other (toe-out) by enough to cancel the disparity.
  - The ball test's stereo check will show which: positive disparity on a lone ball rules out toe-out.
- **Focus mismatch.** On the same target, the left camera scored about 8.5 and the right about 31 (`CAMERAS.md` §6). The user chose not to turn either lens. Recheck at 1–1.5 m before calibrating.
- **Untested change.** `can_detect.py --ref-distance` now locks the scale after about 3 s. Tonight's run used the earlier version, which kept re-scaling, so moving the jar nearer or farther did not hold. The fix has not run on the cameras yet.
- **Assumed geometry.** The spike scripts assume 1280×800 frames, a 933 px pinhole focal length and parallel, level cameras. macOS once delivered 1280×720. Calibration (R5) replaces all of this.
- **Bar geometry not measured.** Baseline, lens height and tilt are still unmeasured.
  - Guidance from the 2026-12-12 discussion: a 0.8–1.0 m baseline about 1.2 m from the bounce zone; cameras parallel on one rigid bar (no toe-in needed); tilt set by rotating the rod.
  - Not yet decided against measurements.

### Ball tests, 2026-12-12 evening (Mac, cameras re-set on the bar)

Not plan gates; early ping-pong numbers that need no calibration. Tool and commands: `spike/ball_bounce.py`, `spike/README.md` "Ball tests".

- **Ball on table and on paddle:** restitution three independent ways (flight-time ratio, apex ratio, impact speed ratio). Early R11 values, to replace MuJoCo placeholders until the Windows measurement.
- **Hand bounce on a paddle, ~10 s:** bounce period and its spread. A first number for R12's stroke frequency and timing band.
- **Tracking through impact:** share of frames with the ball within ±20 ms of each impact (R7 preview), and roundness at speed (blur under auto exposure).
- **Scale check:** depth from gravity vs depth from ball size per camera; with a taped baseline, g from the stereo track.
- **Also tonight if time:** the 1–1.5 m focus check (`cam_check.py`). The left/right order on the Mac is confirmed.
- **Rig for these tests (2026-12-13):** bar low, just above knee height, cameras close to level (slightly down), black background added. Baseline still untaped.
- **Status: steps 1–4 run on 2026-12-13 morning; step 5 not run (no taped baseline).** Results below.

**Run order** (the user runs the takes; Claude starts each camera window as a background command, says what to do in it, and reads each `runs/*/report.json` after a take):

1. **Detector:** `spike/detect.py`. Press `b` with no ball in view, set cutoff ~40, `q` saves.
2. **Table drops:** `ball_bounce.py --label drop`, 3–5 takes from ~30 cm.
3. **Paddle drops:** paddle flat on the table, `--label paddle`, 3–5 takes.
4. **Hand bounce:** ~10 s on a hand-held paddle at ~25 cm, `--label hand`.
5. **Optional stereo scale check:** add `--baseline <taped m>`.

**Check after each take:**
- `e_time`, `e_height` and `e_speed` agree within a few %.
- The ball is found in most frames.
- Tracking within ±20 ms of impact is at least ~70%.
- The `Z_g / Z_size` ratio is ~1.0.
- With `--baseline`, `g fit` is ~9.8.

If a result points to a bug in `ball_bounce.py`, fix it and note it here.

**When done:** replace the results line below with the restitution (table, paddle), the hand-bounce period and its spread, tracking through impact and the scale check. Add measured camera facts to `CAMERAS.md` §4.

- **Results (run 2026-12-13 morning, Mac; takes in `runs/20261213-*`):**
  - **Setup differed from the plan.** The drops were onto the **floor** (not a table), from about waist height, so the user stayed out of frame. The "paddle" was a **rectangular book**; the real paddle is at the lab. Detector settings: cutoff 40, radius 16–98 px, roundness ≥ 0.56.
  - **Floor restitution: about 0.92–0.93** (10 takes; medians of the 14 camera views with ≥ 8 bounce pairs). Flight-time ratio 0.927 (range 0.89–0.95), apex-height ratio 0.922 (0.87–0.94), speed ratio 0.934 (0.86–1.02). The three methods agree within ~1%. Air drag over the ~1 m drops makes these read slightly low.
  - **Book on the floor: about 0.45–0.55** (takes 6–9). The second flight lasts ~0.45 of the first (0.39–0.50). The first rebound reached 8–11 cm from a drop of ~30 cm. After that, the ball made steady ~1 cm hops ~0.1 s apart. These are real motion: the book was probably rocking. **This is not R11.** Paddle restitution is still to be measured with the real paddle at the lab. The per-take `e_*` medians for these takes are dominated by the small hops, so don't use them.
  - **Hand bounce on the book (9 takes, one of them 104 s):** the bounce period is **0.38 s median** (left camera, 336 flights). The spread is **about 8–15% (27–58 ms standard deviation)** within a take; the steadiest take (hand7) was 0.343 s ± 27 ms. The apex from flight time was ~11–20 cm, lower than the ~25 cm aimed for. Out/in speed ratio ~1.0: the hand made up for the book's low bounce, so this is not restitution.
  - **Tracking through impact.**
    - **Floor: good.** 91% of 309 impacts had the ball in ≥ 70% of frames within ±20 ms.
    - **Book in the hand: poor.** The median was 20–40% of frames (left camera). The ball disappears for 3–4 frames (25–35 ms) at each contact, because it merges with the bright book into one blob that fails the size and roundness test.
    - The arc fits bridge the gap, so the period and impact times are still usable.
    - **Confirmed with recorded frames** (`spike/ball_clip.py`, `runs/20261213-*-clip-hand*/contacts.png`). In every missing frame the ball is plainly visible, touching the book. With a dark cloth over the book and the book held below lens height, the book cover, the hand and the sleeve still pass the cutoff of 40 (the background behind the bounce zone was a grey curtain, not the black cloth). The ball's blob joins the book's and is rejected. It is a merge in the detector, not the book hiding the ball. Retaking with the book below the lenses did not fix it.
    - **Fix found by replaying the clip** (`spike/replay.py`, user-tuned): **cutoff 102** instead of 40. The ball is near-white; the cover, hand and sleeve are not.
      - On `clip-tune3` (left camera, 16 contacts), tracking through contact went from 80% median (71% of contacts ≥ 70%) to **100% (all contacts)**. The radius and roundness limits made no difference there.
      - **Two-camera check** (`clip-tune2cam1`, saved settings now cutoff 102, radius 12–60 px, roundness ≥ 0.65): **95% of contacts tracked in both cameras** (left was 14% at cutoff 40, right 92%). The ball's radius shrinks ~2–3 px at the higher cutoff.
      - Not yet checked on a smaller, faster ball at ~1–1.5 m. The rig was re-aimed for the hand bounces, so the floor is no longer in view. Recheck on the first Windows recordings: the minimum radius of 12 px and roundness ≥ 0.65 should leave room, since this morning's fast frames were ~0.72–0.80 round at cutoff 40. There the ball is smaller and blurs more, and the saved radius ≥ 19 px and roundness ≥ 0.75 may reject it.
    - **For R7:** the paddle face the cameras see must be dark, or its blob must be masked using its known pose; otherwise the tracker goes blind at contact.
  - **Scale check: `Z_g / Z_size` ≈ 1.2–1.4 in every take** (floor at ~0.5–1 m, hand at ~0.5 m). This is not motion blur: using only in-flight frames where the ball was round gives the same ratio. The timestamps look right: the flight times give a ~60 cm first rebound from a ~1 m drop, which fits with drag. So the ball's radius in pixels reads ~25–30% large relative to gravity, or the pixels are not square. Settle it with the stereo check (`--baseline`, step 5, not run: the bar is untaped) or with calibration (R5).
  - **Camera timing over all 47 takes (94k frames):** 119.4–120.8 fps, median frame interval 8.0 ms, 4.1% of frames late (more than 1.5 intervals), longest gap 55 ms (median of the per-take longest gaps: 20 ms).
  - **Timing offset between the two cameras (R2/R4 preview, from these takes):** the same floor impact was timed in each camera separately and the two times compared.
    - **Left minus right: +0.3 ms median, 1.1 ms standard deviation** (91 impacts from 8 drop takes; interquartile range −0.2 to +0.9 ms).
    - The take medians range from −0.1 to +2.3 ms, and there is no drift within a take (~0.02 ms/s).
    - Because each frame carries its own timestamp, this measures the difference in pipeline delay that matters for fusing the two streams, which is far below the 8 ms frame interval.
    - About 1 ms is ~4 mm of ball travel at 4 m/s.
    - So on the Mac, a hardware trigger (R4) does not look needed. The hand-bounce takes were not usable for this (the ball was lost at contact).
    - This does not measure the delay common to both cameras (glass-to-glass latency), which is still open for R2.
  - **Bugs:** none found in `ball_bounce.py`. Known limit: a resting or rolling ball produces small "flights" that pollute the `e_*` medians. Read the per-flight list for takes that end with the ball rolling.
  - **Not done:** step 5 (stereo scale check; it now uses the calibrated baseline, as the gravity check in R5 below) and the 1–1.5 m focus check.

### Next: 2026-12-13 on the Windows laptop

1. **Optional: tape the bar** (lens-to-lens distance, lens height, tilt; record them in `CAMERAS.md`).
   - Changed 2026-12-13 from required to optional, because calibration (step 5) gives the baseline more precisely than a tape can. The optical centres sit inside the lenses, so a tape between lens fronts is only good to a few mm.
   - It remains a 2-minute check for a gross scale error in calibration (wrong square size, mm entered as cm).
   - Lens height and tilt aren't given by calibration (it relates the cameras only to each other) and aren't needed for tracking, since gravity's direction comes from the ball arcs. They help set the rig up the same way in the lab.
2. **R1 on Windows:** both cameras stream together. Then fix camera order and orientation for Windows in `spike/cams.py`, and confirm left/right with the cover-one-lens test.
3. **Focus check** at 1–1.5 m with `cam_check.py`, before any calibration.
4. **R2–R4:** camera characterization. Manual exposure is now add-when-it-fails (R3, 2026-12-13); still worth recording whether Windows can set it.
5. **R5:** calibrate the intrinsics and the camera-to-camera transform on the Windows laptop.
   - **Procedure (2026-12-13): `docs/plans/anipose-setup.md`.** It uses aniposelib-pytorch and a ChArUco board shown on an iPad Pro 11" instead of a printed board. Where it differs from the printed-board notes below, follow that file.
   - **Status (2026-12-13): calibrated on the MacBook**, `calib/20261213-161233/calibration.toml`. Verdict ok, 0.13 px reprojection, baseline 792.3 mm, pinhole lenses (fx ≈ 916–920 px). Cameras are now named camA/camB (`CAMERAS.md` §6). Gravity check passed: |a| median 10.15 m/s² over 6 drops, triangulated with the calibration (`calib/gravity3d.py`). Cameras are toed in ~41°, so the parallel-camera stereo in `ball_bounce.py` doesn't apply. Tape check passed (790 mm vs 792.3 mm). **R5 gate passed.** Desk frame (Z up, origin at the iPad centre in the bounce zone) added: `calib/20261213-161233/world_frame.npz`, floor residual 1.12 mm (`calib/desk_frame.py`). Static check passed: a resting ball reads z 22.1 mm (expect 20), and on top of the Classico jar (about 6.5 in, 165 mm) 186.1 mm (expect ~185) (`calib/static_check.py`). The ~3% high g is mostly air drag (rising 10.3, falling 9.9 m/s²; drag fit gives g = 9.70), not a calibration error. Drag is worth ~0.5–2 m/s² at bounce speeds, so a ballistic predictor that ignores it overestimates the apex and has the falling ball arrive a little later than predicted.
   - **Target (2026-12-13 discussion): a printed ChArUco board**, with `cv2.aruco` and `cv2.stereoCalibrate`. Unlike a plain checkerboard, partial views count, which matters because the two views overlap only partly on an 0.8–1 m baseline.
   - **Measure the printed board.** Don't trust the "100% / Actual Size" print: printers are commonly off by around 0.5–2%, and paper stretches. Measure the span of as many squares as possible with a good ruler or calipers, and give OpenCV the measured square size. Scale error goes straight into the baseline (1% ≈ 8 mm on 0.8 m).
   - **Mount it flat and rigid** (foam board, acrylic or glass). A bowed sheet biases the lens model.
   - **Make it larger than Letter/A4** if possible (A3/tabloid, or a print-shop foam-board print). At 1–1.5 m a Letter sheet fills only a small part of the frame, so distortion needs many poses at the edges and corners.
   - **Still poses only.** The cameras free-run unsynchronized (up to ~4 ms apart), so a moving hand-held board gives mismatched stereo pairs. Use a stand or rest the board, and capture only when it is still. Take 20–40 poses spread across both views, including tilted ones.
   - **Use the tracking mode and exposure:** 1280×800 (not 1280×720), with manual exposure short enough to avoid blur (not needed in the end: still poses don't blur, and R3 is now add-when-it-fails).
   - **Expect** a reprojection error of a few tenths of a pixel, a baseline good to a few mm and an angle around 0.1°. The "<1 mm / <0.1°" claim holds only if the board's measured scale is that accurate.
   - **Check the calibration's scale with gravity (main check).** Calibration takes its whole scale from the board's square size, and an error there goes unflagged. Run `ball_bounce.py --baseline <calibrated baseline>` on a few drops or bounces: `g fit` should come out ~9.8 m/s². This also tests the timestamps and the tracking chain. If step 1's tape was taken, compare it too (agreement within a few mm).
   - Calibration also replaces the assumed 933 px focal length, and should explain the ~1.3 `Z_g / Z_size` gap from the ball tests.
6. **Optional accuracy check:** re-run the jar pick with `--baseline` (or the calibration) and compare the reported distance with the tape.

Treat all Mac camera numbers as provisional. The Windows results replace them in `CAMERAS.md`.

### After that

- **Tracker (R7), started 2026-12-13:** `spike/track3d.py`, a live two-camera 3D tracker in the desk frame (timestamp pairing, `cg.triangulate`, line-fit velocity). Confirmed live on 2026-12-13 after two fixes: a per-launch camB delay locked from calibration tosses at setup, and a per-frame ±1-frame choice for late-stamped frames (rejected 4–6%, 0.4–0.5 px, a_z ≈ −10). R9 bounce events added the same day (`spike/events.py`). Next: R8. Details and limits: `docs/plans/anipose-setup.md` "Tracker, first version" and "Bounce events".
- **Bounce work:** `sim_follow.py` (paddle follows a tracked ball) has not been run in this session. Step 5 (controller in MuJoCo, R12–R16) can start with placeholder physics, as F1's parallel-work note allows.
  - **Implementation plan (2026-12-13): `docs/plans/2026-12-13-2101-feat-mujoco-bounce-sim-plan.md`.** A new `sim/` package with a servoJ-like command-path model, an analytic impact law, a camera model feeding `spike/events.py`, the staged R13 ladder, and a lag × restitution sweep. It also produces the R8 gate (R28) and the R10 curvature (R29; superseded 2026-12-14: the paddle is standard and flat).
- **Lab-owner request (R20, R21):** still to send. It is scheduled for week 1 because R18 needs the arm's software version.

---

## Product Contract

### Summary

The project builds a portable stereo vision rig: both B0332s on one rigid bar, with their own lights and backdrop. It also builds a reactive bounce controller, a mirror law that moves the paddle against the ball's height, for a standard flat paddle held in the lab arm's two-finger gripper. Both are proven at home against real camera data, MuJoCo and URSim, then taken to the lab for one scripted weekend. Every home stage ends in a pass/fail gate. The weekend only measures what needs the arm, picks parameters, and runs the bounce.

### Problem Frame

The arm is a shared lab UR10e, and access is assumed to be a single weekend. Its software version, safety limits and network settings belong to the lab, and every value in `ARM.md` §2 is still blank. UR does not publish the servoJ tracking lag. MuJoCo reproduces neither that lag nor speed scaling nor safety stops (`ARM.md` §7.2, §10). A failure during the weekend cannot be retried until another booking. Tuning on the real arm also spends a protective-stop budget: more than 50 stops of one type on one joint within 8 h raises error 163 (`ARM.md` §6).

The two B0332 cameras are already bought. They are monochrome, so Hexa-Bouncer's orange-colour ball detection does not carry over. The home window before the weekend is 2–4 weeks.

### Key Decisions

- **World-fixed cameras on one rigid stereo bar.** (session-settled: user-approved — chosen over mounting the cameras on the arm or paddle as Hexa-Bouncer did: the same rig works at home and in the lab, nothing is added to the lab's arm, and ball tracking does not depend on the arm pose at each exposure.) Governs R5, R6, R19.
- **Bounce strategy: a mirror law, reacting to the ball with no clock.** (session-settled: user-directed, 2026-12-14: "we are ditching the rhythm strategy"; "i think that mirror law makes sense for this scenario".) The paddle's height mirrors the ball's predicted height one arm lag ahead, `z_nom − α·(z_ball − z_nom)`, with α set from the ball's energy. So the timing comes from the ball, and Saturday's lag measurement (R22) sets the look-ahead. Governs R12, R13, R16.
  - **Fallback: a scheduled strike on each bounce** (Rapp 2011, Hexa-Bouncer). The paddle rests, and each strike is timed from the predicted impact minus the measured lag. It is used if the mirror law fails in sim.
  - **Superseded: a rhythmic stroke with camera trims** (session-settled 2026-12-12). It was chosen over Rapp's hit-each-bounce because it is the least sensitive to an arm lag that can only be measured during the weekend, and because it gives one repeatable motion to clear in URSim. It was dropped because every working reference reacts to the ball, the lag takes only minutes to measure on Saturday, and in sim most drop-set failures came from the rhythm's phase at the drop (see Current Status, 2026-12-14 late night).
- **Home proves everything that does not need the arm, and the weekend runs from a script.** The single weekend leaves no room for discovery work on the arm. Governs R17–R25.
- **The controller is tuned across a range of arm delays.** ServoJ lag can only be measured on the arm, so Saturday's measurement selects a parameter set instead of forcing a redesign. With the mirror law, the measured lag also sets how far ahead the ball's height is predicted. Governs R14, R15, R23.
- **Hardware camera sync is deferred.** The cameras free-run with per-frame timestamps. A trigger is added only on the condition in R4.
- **White ball, dark backdrop, the rig's own lighting.** The sensor is monochrome and the lab's lighting is unknown. Governs R6.
- **A standard flat paddle, held by the lab's two-finger gripper.** (user-stated, 2026-12-14: "the robot in the lab uses 2 prong grippers … there is not direct paddle attachment"; "the paddle is flat not curved … its a standard paddle".) Replaces the home-built concave paddle and its flange adapter. Governs R10–R13, R16, R20, R22.

### Home vs Lab

What can be settled where. "Fully" means the lab weekend does not need to revisit it.

| Question | At home (cameras + sim) | Lab weekend |
|---|---|---|
| Do both cameras stream together at speed? | Fully (R1, R2) | — |
| Camera latency, jitter, timing offset between the two | Fully (R2) | — |
| Ball detection and 3D tracking accuracy | Fully, on the rig (R5–R8) | Quick re-check after setup |
| Ball drag and paddle restitution | Fully, with the real paddle (R11) | — |
| Does the mirror law hold a stable bounce? | In MuJoCo across a delay, lag-error and restitution sweep (R12–R15) | Confirmed by bounce runs |
| ServoJ lag and command-path delay (the mirror's look-ahead) | Only as a swept range | Measured Saturday (R22) |
| Robot clock vs laptop clock offset | Method only, against URSim | Measured Saturday (R22) |
| Camera bar to robot base transform | Procedure rehearsed (R19) | Measured Saturday (R22) |
| Controller accepts the scripts; watchdog and stop handling | URSim at the lab's version (R18) | Run for real |
| Speed scaling under the lab's safety limits | URSim with the lab's limits, once known (R18) | Dry run of the mirror motion, no ball (R22) |
| Real dynamics and torque-based protective stops | Not testable | Only on the arm |
| 500 Hz loop timing while vision runs | Fully (R17) | Re-check on the lab network |
| Paddle payload, CoG and TCP | Paddle measured on the bench (R10); gripper values from the lab owner (R20) | Gripper + paddle entered on the arm (R22) |
| Does the grasp hold the face tilt through paddle motion and impacts? | Mock grip: a vise with rubber pads like the fingers' (R10) | Grasp, measure tilt, dry run without a ball, measure again (R22) |

### Requirements

**Camera bring-up**

- R1. Step 1 of the home work is a connectivity check. Both B0332s enumerate on the Windows laptop at the same time, and each streams MJPG at its fastest advertised mode without dropping out while the other runs.
- R2. For each camera alone and both together, measure: achieved frame rate and frame-interval jitter per mode, dropped frames, MJPG decode time, glass-to-glass latency, and the timing offset between the two cameras. The modes include 1280×800 (Arducam lists both 120 and 100 fps) and 640×400 at 210 fps. The results go into `CAMERAS.md`.
  - **Latency needs its own test (2026-12-14).** `spike/track3d.py` stamps a frame when `cap.read()` returns. So any receive time minus that stamp, downstream, measures only transport and processing after arrival, not glass-to-glass latency. Film an event whose time the laptop knows (for example, an LED it switches, or an on-screen timer with the screen's own delay accounted for) and compare that time with the frame's stamp. This ties in with the open question of how Windows stamps frames (driver sample time or arrival time).
- R3. Start with auto exposure. Switch to manual exposure (auto exposure and auto gain off, about 2 ms or less, so the ball blurs less than 5 mm at 2.5 m/s) only when auto exposure is shown to fail. (Decided 2026-12-13, minimal-first: in the home ball tests the ball stayed detectable under auto exposure up to ~4 m/s, roundness ~0.75–0.85, and OpenCV can't set exposure on macOS.)
  - Failure triggers: the R8 replay shows impact-time or position errors too large or too noisy for the controller; or the ball is lost or false blobs appear as the image brightness shifts (arm, paddle or hand in view); or the frame rate drops in dim light (a 63 ms gap was seen at home). Record which one fired, here, before adding manual exposure.
  - How, when needed: `uvc-util` on macOS (untested, `docs/plans/anipose-setup.md`) or the Windows camera backends.
  - If manual exposure is added: manual means fixed for the length of a run, not fixed for the project. The exposure (and gain, if any) is set again in the lab, under the rig's lights with the lab's room lighting on, and the detector's brightness cutoff is re-tuned after it with `spike/detect.py`. Record the home and lab values in `CAMERAS.md` §4. (User, 2026-12-13.)
- R4. Each frame carries a capture timestamp on the laptop's clock, and the two free-running streams are fused by timestamp. A hardware trigger is added only if tracking misses its R8 accuracy gate because of the timing offset between the cameras.

**Vision rig and tracking**

- R5. Both cameras mount on one rigid bar that travels as a unit. Intrinsics and the camera-to-camera transform are calibrated at home and stay valid in the lab as long as the bar is not disturbed.
- R6. The rig brings its own lighting and dark backdrop, and the tracker finds a white 40 mm ball by brightness. Detection does not depend on the lab's lighting.
- R7. The tracker reports the ball's 3D position and velocity in real time from both cameras. It keeps lock through paddle contact and re-acquires the ball after missed frames.
  - The paddle face the cameras see is dark (as Rapp's racket was), so the ball's blob does not merge with it at contact (ball tests, 2026-12-13).
  - Undistort only the ball's centre (`cv2.undistortPoints`), not whole frames.
  - Start minimal: the predictor is a least-squares parabola on the current arc (as `ball_bounce.py` `fit_arcs` already does), with gravity left free so it absorbs most of the drag. Add a Kalman filter only if noise forces the per-bounce commit (R13) too late. Add drag only if predicted impact times come out consistently late. No spin (Magnus) model: Rapp needed drag and spin only to catch thrown balls. (2026-12-14: an outside draft's 6-state Kalman filter was reviewed against this rule and not adopted. No noise failure has been shown; see Current Status.)
  - Frame gaps are logged, not handled. Coasting through gaps and stream-health checks wait until a gap is seen to cost a run.
- R8. Tracking accuracy is checked against measured ball positions on a stand and on real hand-tossed and hand-bounced balls, and must meet a gate threshold derived from what the controller needs in sim.
  - Method (Rapp 2011, Fig. 6): take the parabola fitted to each whole arc as the true path, replay recordings frame by frame, and plot the error in predicted impact time and position against the number of frames seen. The gate is the frame count at which the error falls inside the controller's tolerance. This works on the recordings already in `runs/`.
  - **First measurement (2026-12-13), no gate yet** (the controller's tolerance comes from R12–R16). Tool: `spike/r8_predict.py runs/<take> --pred fixed|free`, which writes `r8_predict*.json` into the take for comparing takes. For each flight it predicts the next impact from the first N points after release and compares with the whole-arc fit (g free). Take `-191657-track3d-paddle-taped`: 116 hand bounces, 125 Hz, 428 ms median flight.

    | Seen | Predictor | Position, median / mean | Speed, median / mean | Time, median |
    |---|---|---|---|---|
    | 64 ms (N 8) | g fixed 9.81 | 8 / 12 mm | 0.10 / 0.11 m/s | 3 ms |
    | 120 ms (N 15) | g fixed | 6 / 9 mm | 0.05 / 0.08 m/s | 6 ms |
    | 250 ms (N 30) | g fixed | 3 / 5 mm | 0.07 / 0.08 m/s | 9 ms |
    | 120 ms (N 15) | g free | 7 / 12 mm | 0.15 / 0.18 m/s | 26 ms |
    | 250 ms (N 30) | g free | 3 / 6 mm | 0.04 / 0.07 m/s | 5 ms |
    | **Rapp, 250 ms (60 Hz, N 15)** | drag + spin, UKF (green) | ~20 / ~35 mm | ~0.09 / ~0.14 m/s | not plotted |
    | **Rapp, 250 ms** | naive (red) | ~85 / ~110 mm | ~0.53 / ~0.55 m/s | not plotted |

    Rapp's values are read off Fig. 6 by eye. Rapp's case is harder: the first throw from a person (~1 m arcs), with a drag + spin ground truth.
  - Findings: position is ~5x better than Rapp's juggling setup at the same time seen, even with the naive predictor. Fixed g is better early (the free-g fit is unstable before ~25 points: impact time off by 25–145 ms, and at N ≤ 5 some arcs never come down). Free g is better late, because it absorbs drag: fixed g plateaus at ~0.07 m/s and ~8 ms late on the impact. This contradicts R7's "gravity left free" for an early commit. A likely fix is fixed g with a drag term, or fixed g early and free g late; decide when R13 sets the commit time.
  - **Gate from sim (2026-12-14, `sim/README.md` "Prediction-error tolerance"):** the controller tolerates an impact-time error of **±10 ms** (pass rate unchanged; ±20 ms drops it from 80% to 24%) when it commits at the apex event, ~17 frames and ~195 ms before impact. Impact-position error up to 10–20 mm makes no measurable difference. So the gate is the impact *time*: within ±10 ms (better ±5 ms) at ~17 frames. The fixed-g plateau above (~8 ms late) is inside it but close; a drag-aware or late-free-g predictor is the first fix if R8 lands worse.
    - **Measured with the rhythm (2026-12-14).** The mirror law drives the paddle from the ball's predicted height, so a prediction error moves the paddle's timing and impact speed directly. The sim's third pass re-derives the gate for the mirror law.
    - **Gate for the mirror law (sim third pass, 2026-12-14):** **impact time within ±10 ms, impact position within 20 mm.** The mirror tolerates an assumed lag from 20 ms too short to 10 ms too long (pass rate within 5 points of 98.5%); a timing error in the fit acts like a lag error, so the tighter side sets the gate. A 20 mm position error costs 1.5 points (20 mm is the largest tested). The fixed-g plateau (~8 ms late) is inside the gate. `sim/results/20261214-040914-mirror-lagerr-n200-levelfirst`.
  - **Mirror's predictor on every recorded take (2026-12-14, `sim/r8_real.py`; `sim/README.md`, "Real flights
    through the mirror's predictor"):** 995 hand-bounce and toss flights from 16 takes, predicted from the frames up
    to 84 ms before the contact (the hidden half-window). **Position: median 1.3 mm, 99.8% within 20 mm. Time: the
    real fit calls the contact 4.3 ms early (median; p10 −8.3, p90 −0.4 ms), 97.8% inside −10…+20 ms**, against
    1.1 ms early and 100% for the same flights through the sim's camera model. Cause: the real arcs fit g = 9.45
    m/s² (sim with drag: 9.78), along −z within 1.6°; the frame-alias warp (R9's open issue) is the likely source.
    Cost: like an assumed lag 4 ms too long, about half a point in the lag-error study, and cancelled by rounding
    the lag measurement down (R22). **Gate passed.** If it ever costs runs: give the predictor the g the tracker
    shows (measured from a few tosses at setup), which centres it (−0.2 ms, 100% inside). Then R7's option (a),
    real capture timestamps. `sim/results/20261214-052117-r8-real-vs-sim`, `-052128-r8-real-vs-sim-g945`.
  - Top-down view of the same take, real ball against the release-launched sim: `spike/plot_xy.py` → `xy_topdown.png`, `xy_topdown_zoom.png`. Horizontal gap at the apex: median 0.7 mm, p90 3.3 mm, one 36 mm outlier (#76, likely a tracking glitch). This measures how ballistic the ball is, not prediction, so it is not comparable with Rapp.
- R9. The tracker gives the controller what the mirror law needs: the ball's predicted height and vertical speed at any moment (including one arm lag ahead and through the hidden contact window, from the fitted parabola), the predicted impact point, the ball's energy (apex height) and lateral drift. (Changed 2026-12-14 with the strategy; it was impact time, apex height and drift for the rhythm.)
  - **First version done (2026-12-13):** `spike/events.py`, run live by `track3d.py` (`events.jsonl` per take). One impact event (time, position, v_in, v_out, period, drift `dxy`) ~58 ms after each impact, one apex event (time, height, sideways speed) ~5 ms after each apex. On three hand-bounce takes: period 0.32–0.34 s, apex ~13 cm above the hand, drift ~45 mm per bounce. Open for R8: the tracker's frame alias warps every other arc, moving impact and apex times by up to ~6–11 ms (p90); apex height is unaffected. Details: `docs/plans/anipose-setup.md` "Bounce events".

**Ball and paddle physics**

- R10. ~~A slightly concave paddle and its ISO 9409-1-50-4-M6 flange adapter are built at home.~~ **(2026-12-14)** A standard flat ping-pong paddle, held by its handle in the lab's two-finger gripper. Its mass, CoG and TCP offset (gripper TCP + grasp point to face centre) are measured for the arm's payload setup. The flange-bolt rule (`ARM.md` §5) no longer applies to the paddle.
  - **Grasp (default, now modelled in the sim for the Hand-E):** the tool axis points along the handle toward the blade, and the fingers close on the handle's **top and bottom faces**, so the line through both fingers is the face normal. Friction then only has to stop the paddle turning in its own plane, which keeps the face level. Avoid closing the fingers across the handle's width: that leaves the face free to pitch about the fingers, with the blade as a 10–15 cm lever for every impact.
  - **Paddle choice:** a **straight (ST) handle** suits two parallel finger pads; a flared or anatomic handle touches them along a line and can rock. **Black rubber up**, white logos taped over (dark face, findings above). Keep the fingers and gripper body back from the blade, so the ball cannot land on them and the cameras still see the face.
  - **Hand-E fit (2026-12-14):** the handle's 24 mm thickness fits the 50 mm stroke; the 24 mm-wide fingers hold its last ~40 mm, pushed in to just short of the finger base. The blade's centre then sits ~0.30 m from the flange.
  - **Add only if the tilt test fails:** a sleeve on the handle with flats and a shoulder that seats against the fingertips, so every grasp lands the same way.
  - **Test at home:** clamp the handle the same way in a vise with rubber pads. Tap the blade's edge and shake it; the face tilt (measured with the cameras) should not move.
- R11. Ball drag and paddle restitution are measured with the cameras on that same paddle (drop tests from known heights and hand-bounces), and the values replace the placeholders in MuJoCo.
  - Measure restitution with the paddle **held by its handle in the mock grip** (R10), not lying on a table. The sponge rubber and the finger pads set e_n and e_t; the sim sweeps e_n 0.75–0.92 and e_t 0.6–1.0, so check the measured values fall inside.

**Controller and simulation**

- R12. In MuJoCo, the paddle (flat, per R10) mirrors the ball vertically. Its commanded height is `z_nom − α·(ẑ_ball − z_nom)`, where `ẑ_ball` is the ball's predicted height one assumed arm lag ahead. The paddle sinks while the ball rises and rises while it falls, so the two meet at `z_nom` with the paddle moving up at about α times the ball's speed. α is set from the ball's energy error, so a weak bounce gets a firmer hit and a high one a softer hit. Before any sideways trims are added, the vertical mirror alone must hold the bounce height across a usable band of error in the assumed lag. (Rewritten 2026-12-14 for the mirror law.)
  - **Predicted, not raw.** The camera loses the ball for up to 168 ms around contact, and the arm lags 10–120 ms. So the mirror runs on the ball's fitted parabola (the existing fixed-g fit), evaluated at now plus the assumed lag.
  - **The energy term is part of the minimal version.** With a fixed α, each impact multiplies the ball's speed by e + (1+e)·α. Only drag pulls the height back, and weakly, so a height error barely settles.
  - **Open (sim third pass), answered 2026-12-14 in the entry below:**
    - α0 and the energy gain;
    - `z_nom`;
    - how the paddle eases from rest into the mirror path on the first fall after a drop;
    - what the velocity reversal at contact (a step of about 0.4 m/s) costs under the Hand-E acceleration limits;
    - how much lag error it tolerates.
  - **Sim third pass (2026-12-14): built, it works, and it is the default.** `sim/mirror.py`; numbers in `sim/README.md`, "Third pass".
    - **Parameters:** α0 0.099 (the steady bounce's paddle speed over ball speed, with drag; 0.081 without), energy gain 0.6 per metre of apex error (about half the one-bounce value; Buehler, Koditschek and Kindlmann's form as restated by Brogliato et al. 1999), α clamped to 0–0.3, `z_nom` at the working point (about 2.5 cm of travel for a 25 cm apex).
    - **The turn at contact needed a fix:** reversing at the contact made the arm's smoothing turn the paddle before the ball arrived (paddle slow, or moving down at 40 ms lag). The paddle now keeps rising for half the assumed lag, then joins the rebound's mirror path smoothly. Its actual acceleration near a contact is then no higher than elsewhere (median 5.7 vs 6.3 m/s²).
    - **The first fall needed an ease:** jumping onto the mirror path on the first fit gave first hits at −0.7 to 7 times the intended speed. α now eases in over the first fall: 1.00–1.28 times. Low drops (below ~19 cm) can still be hit 3–4 times too hard.
    - **The vertical mirror alone holds the height** (98.5% with a level face, stage 1 only) **across the lag error tested**: with stages 1–4, an assumed lag 20 ms short to 10 ms long stays within 5 points.
  - **Fallback if the mirror law fails in sim: the scheduled strike** (Rapp 2011, Hexa-Bouncer). The paddle rests below the impact point. One strike starts the assumed lag plus the strike's time to impact before the predicted impact, then the paddle returns to rest. Profile candidates:
    - Rapp's step up, with the racket at full speed at impact;
    - Hexa-Bouncer's fixed up-and-down strikes (`Controlling/Controller.cs:78-81`: 0.15–0.225 s, 0–9 cm up);
    - a constant-speed stretch through the impact height, which should tolerate timing error best.
  - **Superseded (2026-12-14): the steady stroke, kept as history.** Stroke for apex 25 cm, e 0.85, a_impact −g/2: 2.215 Hz, 29.7 mm amplitude, paddle up 0.216 m/s at impact, peak 0.41 m/s and 5.75 m/s². Open-loop timing band at 40 ms lag: a first impact between −150 and +92 ms of the designed phase settles back to 25 cm (54% of random drop phases). A low-peak variant (peak 0.27 m/s) exists for a low lab speed limit. `sim/README.md` sections 5 and 8.
- R13. The cameras drive the paddle continuously. The vertical mirror (R12) runs on the ball's predicted height, the paddle follows the predicted impact point sideways, and lateral drift is corrected by tilting the paddle. (Rewritten 2026-12-14 for the mirror law.)
  - **Built in stages (decided 2026-12-13: start minimal, add complexity only when sim shows the previous stage failing; ladder redone for the mirror law on 2026-12-14).** Record in this plan which stage failed and why before adding the next.
    1. **Vertical mirror with its energy term, face level, no sideways motion** (R12).
    2. **Paddle follows the ball sideways**, paddle face level (`spike/sim_follow.py` already does this).
    3. **Reflection-law tilt** (Rapp 2011, eq. 2): paddle normal `n = normalize(v_out − v_in)`, with `v_out` straight up and `v_in` the predicted impact velocity. Expected to be needed early: a 1° mounting/TCP error adds about 8 cm/s of sideways speed per bounce, and Rapp lost the ball "after a few bounces" without correction.
    4. **Integral term on impact-position error**, added to the tilt, only if the ball settles off-centre. It removes a constant mount offset over a few bounces. No P or D term unless a need shows. (The rhythm sim integrated the per-bounce drift; see the ladder record below.)
    5. **Later stages, each only after a shown sim failure that calls for it:**
       - updating the sideways target and tilt until shortly before impact instead of once per bounce (the pasted note froze them about 35 ms before contact);
       - a rule for a stale track (no new frames long after the predicted contact);
       - the scheduled strike (R12 fallback) in place of stage 1.
    - **Superseded (2026-12-14):** the rhythm ladder's stage 1 (open-loop stroke) and stage 5 (timing trim with per-bounce fallback, AE1 as it stood).
  - Unknown: whether the slightly concave paddle (R10) keeps the ball centred well enough that stages 3–4 aren't needed for 10 s. The sim decides. **Moot (2026-12-14):** the paddle is flat, and the sim needs stages 3–4 even with curvature.
  - **One commitment per bounce** (Rapp's sample-and-hold), now for the sideways trims only: each bounce's sideways target and tilt are computed once, at a fixed point (as now, at the apex event), not re-planned every frame. The vertical mirror updates every control cycle from the latest fit.
  - **Superseded (2026-12-14):** "Not built: Rapp's strike-each-bounce controller, even as a sim baseline. It needs the arm's delay `T0` known in advance." It is now the fallback to the mirror law (R12). Saturday's lag measurement (R22) would give `T0`.
  - **Ladder record for the mirror law (sim third pass, 2026-12-14; 200 nominal drops, the same as the rhythm's 154/200):** stage 1 0/200 (walk-off 198: the face's tilt bias of up to 1° pushes the ball sideways every bounce; with a level face stage 1 passes 98.5%); +2 0/200 (walk-off 199: the paddle follows only 50 mm); +3 11/200 (walk-off 186: the real face is tilted, so the speed comes back every bounce); +4 182/200 (walk-off 14, 13 of them within 1.5 s); then the first commitment after a drop kept level, since 4 frames of a hand drop can't measure its sideways speed: **197/200**. No stage skipped; stage 5 (timing trim) has no stroke to act on. Stage 4 still integrates the per-bounce drift. Not built: a centring term (a 20 mm off-centre drop on a 1° face settles 28 mm from centre with the follow at its limit; 1 of 200 nominal failures sits there). `sim/README.md`, "Third pass", section 2.
  - **Rhythm-era records below (superseded 2026-12-14, kept as history).** Stages 2–4 carry over, but their numbers were measured on top of the stroke, so the third pass re-runs the ladder.
  - **Second pass (2026-12-14, sim):** the two open code-review findings are closed, and neither fix is kept.
    - Retrying a failed commitment (and committing without an apex event) gave 154/200 against 154/200 on the
      same drops, so it was reverted. No commit attempt failed in any failed run.
    - Stage-4 anti-windup wasn't built: no commitment reached the tilt clamp.
    - New finding, not fixed: the first commitment after a drop tilts the face from 4 noisy frames (median
      0.83°), and that drives the quick walk-offs.
    - `sim/README.md`, section "Second pass".
  - **Ladder record (2026-12-14, sim, 50 randomized drops at nominal reality):** stage 1 0/50 (walk-off 43); +2 0/50 (walk-off 42: the ball's sideways speed grows past the follow limit); +3 0/50 (walk-off 33: a constant TCP/mount tilt re-adds speed every bounce); +4 28/50 (dead ball 19: bad-phase drops); +5 31/50, then 40/50 after limiting the phase-shift rate and committing earlier on the first fall. No stage skipped. Stage 4 integrates the per-bounce drift (`dxy`), not the absolute position (an integral on position oscillates once stage 3 nulls the speed); confirm this reading. Details: `sim/README.md` section 6.
- R14. The sim models the command path explicitly: a servoJ-like tracking filter plus delay at 500 Hz (`ARM.md` §10). It models the cameras with the frame rate, latency, noise and jitter measured in R2.
  - **Status (2026-12-14): built.** Dead time + critically damped filter + speed/acceleration clamps, swept by total lag with the dead-time share randomized; `fit_from_log` ready for R23 (tested on synthetic logs). Camera: 120 Hz, 4% missing frames, ±1 ms stamp jitter, one-frame alias stretches, 1.09 mm noise (fitted from the taped take), 168 ms hidden around contact, 10–40 ms latency, ±5 mm / 0.5° calibration error. R2's measured values replace these when they exist.
- R15. In sim, the controller bounces a hand-dropped ball for at least 10 s at every point of a swept range of command delays and restitution values. Each point has a stored parameter set, so the lab only has to pick one.
  - The sweep includes a low-energy drop (ball released below the target apex). Rapp's only 2 failures in 100 were balls arriving too flat and dying on the racket. If the low drop fails, R24's script says to drop from at least the target apex.
  - **Status (2026-12-14): not met in sim.** Grid lag 10–120 ms × e_n 0.75–0.92 × curvature (flat, Rc 2.0, 1.0, 0.6 m), 20 randomized drops per cell (a third of them low-energy): 11/160 cells at ≥ 95%. Re-run of the likely lab region (lag 20–80 ms, flat/Rc 2.0/Rc 1.0) with 50 drops per cell: 0/75 at ≥ 95%, best 94%, mean 78%, so the 20-drop passes were noise. Curvature helps most there (flat 72%, Rc 2.0 81%, Rc 1.0 82%). **The paddle is flat (2026-12-14):** flat cells range 52–90%, 80% at lag 40 ms / e_n 0.85, and walk-off is their main failure (126 per 1000 runs vs 46 curved). Weakest: 10 ms lag (20–65%, limited by the placeholder acceleration clamp and delay jitter in the command-path model) and e_n 0.75. Every cell has a stored parameter set (`sim/params/`, all the shared default set) and `python -m sim.sweep lookup --lag … --en … --rc …` picks one on Saturday. Biggest factors in failures: how much of the arm's lag is pure delay, and the stroke phase at release (drop in time with the stroke). `sim/README.md` sections 7–8.
  - **Second pass (2026-12-14):** still not met, and the controller and `sim/params/` are unchanged.
    - 200-drop nominal baseline (Hand-E, lag 40 ms, e_n 0.85): 77%.
    - A drop timed to the stroke gives 92%, or 96.5% with a cue for 25 cm and drops from 22–28 cm. The cued set
      leaves out the low drop.
    - A face within 0.5° gives 83%.
    - The grid hasn't been re-run with a timed release.
  - **Reset for the mirror law (2026-12-14):** the results above are for the rhythm and stay as history. The mirror law is scored first on the same 200 nominal drops (rhythm: 77%), then on the grid. The grid gains an axis for error in the assumed lag (0, ±5, ±10, ±20 ms), because the mirror's look-ahead uses it. The low-energy drop stays in.
  - **UR10e (2026-12-14): not met everywhere, met in the likely lab region.** Same grid on the UR10e: **24/40 cells at ≥ 95%**, mean 94.8%, 70–100%; lag 20–100 ms with e_n 0.85–0.92: 17/18 (mean 99.1%). Every cell equal or better than the UR5e. Failing: lag 10 ms (83%, clamp acting in 249/250 runs), lag 120 ms (88%, walk-offs), e_n 0.75 at some lags (apex runaways). `sim/params/` now holds the UR10e sets (the UR5e's in `sim/params/ur5e/`). This depends on the placeholder acceleration clamp (see R23). `sim/results/20261214-063216-ur10e-grid-flat-mirror`.
  - **Mirror law (sim third pass, UR5e, 2026-12-14): not met everywhere, met in the likely lab region.** Nominal 200 drops: 98.5% (rhythm 77%). Flat Hand-E grid, 8 lags × 5 e_n, 50 drops per cell: **18/40 cells at ≥ 95%**, mean 89%; lag 20–100 ms with e_n 0.85–0.92: 17/18. Failing: e_n 0.75 (mean 78%) and 0.80 (85%), mostly apex runaways and walk-offs; lag 10 ms (73%, the placeholder acceleration clamp acts in every run); lag 120 ms (82%, walk-offs). Every cell has a stored set (`sim/params/`; the rhythm's moved to `sim/params/rhythm/`), and `lookup` works as before. The lag-error axis was left out: ±10 ms moves pass rates by at most 3 points. The low drop stays in (it causes 2 of the 3 nominal failures). `sim/results/20261214-042349-hande-grid-flat-mirror`.
- R16. The paddle's motion stays inside a motion envelope clear of the base's inner cylinder, full extension, wrist alignment and an elbow angle beyond ±160° (`ARM.md` §12 rule 9). Its speeds stay low enough that plausible safety limits do not trigger speed scaling.
  - **Status (2026-12-14, sim):** working pose face up at (0, 0.55, 0.30) m in the robot frame, with margins over the whole stroke range of elbow 68.6°, wrist 2 64.1°, reach 0.23 m, inner cylinder 0.20 m. No envelope violation in any sim run. Stroke peak 0.41 m/s, but the camera trims push the paddle to ~0.9 m/s in typical worst runs and 2.0 m/s in the worst sweep run. Under a 250 mm/s limit (`ARM.md` §9) the trims, not the stroke, would need a speed cap.
  - **Redone for the Hand-E (2026-12-14, sim):** working pose face at (0, 0.85, 0.30) m, handle pointing straight out; margins over the stroke range elbow 34°, wrist 2 47°, reach 0.23 m, inner cylinder 0.20 m. The gripper stays 7.7 cm clear of the ball's space. No envelope violation in any run. Tilt trims slowed to 20°/s, since each tilt now swings the gripper. Peak TCP speed 1.23 m/s at nominal settings and 2.87 m/s in the worst grid run (short lags, clamp acting). Grip-slip study: fine up to ~1° of accumulated tilt, fails beyond 2°. `sim/README.md`, section "Gripper-held standard paddle".
  - **Re-check for the mirror law (2026-12-14):** the pose and margins above were found over the stroke's range. The third pass re-checks them over the mirror's travel (about 2.5 cm vertical for a 25 cm apex) and reports peak speed and acceleration. The paddle still needs about 0.22 m/s up at impact, but the velocity reversal at contact may ask for more acceleration than the stroke's 5.75 m/s².
  - **UR10e (2026-12-14, sim):** working pose face at (0, 1.15, 0.30) m, handle straight out; margins over the range of motion elbow 47°, wrist 2 52.5°, reach 0.39 m, inner cylinder 0.50 m, ball column 7.7 cm. No envelope violation in 2000 grid runs. Nominal peak TCP speed per run median 0.45 m/s, p90 0.55, worst 1.09; peak joint speeds well under the UR10e's 120 °/s on base and shoulder. A 250 mm/s limit would still bite in 1995 of 2000 grid runs. Grip moment worst 0.90 N·m at nominal, 3.30 N·m in one grid run (lag 100 ms, e_n 0.75). Wrist 1 sits about 5.5 cm above the base's plane in this pose: check against the mounting. `sim/README.md`, "UR10e: the lab arm".
  - **Mirror law (sim third pass, UR5e, 2026-12-14):** no envelope violation in 2000 grid runs; worst margins elbow 33.5°, wrist 2 43.5°, reach 0.24 m, inner cylinder 0.19 m, ball column 7.2 cm. Peak TCP speed per run at nominal: median 0.45 m/s, p90 0.60, passing runs ≤ 0.97 m/s (rhythm: median 0.67); worst grid run 3.48 m/s, with the clamp acting. The turn at contact needs no more acceleration than the rest of the motion. **A 250 mm/s limit would bite in 1995 of 2000 runs**, for a median 3% of the time: the mirror needs ~0.22 m/s at impact itself, and the follow and tilt moves add the rest, so a low lab limit means capping those. Grip moment: worst 1.12 N·m at nominal, but 2.57 N·m in one grid run (clamp acting), above the fingers' 2.00 N·m about Z.

**Rehearsal at home**

- R17. The full live pipeline runs on the Windows laptop: real cameras, tracker, controller, simulated arm. The 500 Hz loop holds its cycle while vision runs on the same machine, and loop jitter is measured.
  - **Design notes (2026-12-14, kept from the outside-draft review):**
    - The tracker and the 500 Hz loop run in separate processes (`ARM.md` §12 rule 5: keep the 500 Hz loop free of vision work), joined by a localhost socket. Each message carries the frame's capture stamp, so the controller fits on capture times, as it does in the sim. Python's built-in UDP socket is enough; no new dependency.
    - First test: live `track3d.py` feeding `sim/controller.py`, then the command-path model and the MuJoCo arm, with a real ball dropped and tossed by hand. That is this requirement with the arm simulated.
    - An outlier gate (reject points far outside the workspace, or points implying an impossible jump) and a return to a park pose when the track goes stale. Build these with R18's watchdog work, or earlier if a gap or false blob is seen to cost a run (R7: until then, gaps are logged, not handled).
  - **Status (2026-12-14, home, no cameras): built, run in real time on a recorded take.** `sim/live_send.py`
    sends each 3D point over local UDP: a take replayed in real time, or the live `spike/track3d.py`, run
    unchanged with its tracker class wrapped. `sim/live.py` runs the mirror, controller, command-path model, IK and
    MuJoCo arm at 500 Hz on them, in two modes: **ghost** (the sim paddle answers the real ball, each fall scored
    where it crosses the contact height) and **handoff** (a sim ball takes over from a real fall's fitted state).
    A track that goes stale for 0.25 s ends an episode and the paddle eases back to its start pose. Tests: 8.
    Full results in `sim/README.md`, "Live pipeline with the arm simulated".
    - **Loop:** a tick computes in 0.3 ms (p99 0.9 ms) of its 2 ms; 0–27 of 32,000 ticks over 2 ms late. Bursts of
      10–35 ms came from the laptop's load (the camera session was running), not the code. Read delay 2.8–3.6 ms on
      top of the replay's 12 ms. No point lost. Still to do: the same on Windows with the cameras running.
    - **Ghost on the hand-paddle take:** where the real contact was within 2 cm of the contact height, the paddle's
      timing error is the predictor's (21 of 25 within 1 ms): 4.9 ms early, as R8 found. The hand's contacts spread
      over sd 5.9 cm in height, which the mirror can't follow, so at home use drops onto the board.
    - **Real data steps the command.** Refits on new frames move it up to 15.6 mm in one tick (sim: ≤ 1.9 mm), and
      the first fit of a track that starts mid-flight up to 30 mm (the eased first fall is only for a ball dropped
      from rest). The command-path model's clamps then act on a third of the ticks and, once saturated, oscillate
      (its `qdd_max` is a placeholder and it can't brake), peaking at 2.6 m/s TCP. **Candidate fix, measured, not
      adopted:** blend refits in over the mirror's 50 ms `blend`. Clamp ticks 9464 → 820, replay peak TCP
      2.63 → 1.26 m/s, sim nominal drop set 98.5% → 98.5% (peak 2.04 → 1.58 m/s). User decision: it changes
      every mirror result.
    - **Handoff:** the one drop-like fall bounced 22 times in 10 s in band; two hand-thrown balls (0.33–0.54 m/s
      sideways) walked off after 2 bounces. Add a sideways-speed-at-release study to the sim's drop set if live
      drops show such speeds.
    - **Next (user, cameras on):** lift check (z up 200 mm in `track3d.py`'s window); sender in live mode, lock
      the camB delay, then the runner; drops from rest onto the board, out of view between drops; ghost, then
      handoff. Commands in `sim/README.md`.
- R18. Every weekend script runs cleanly against URSim at the lab arm's software version, in weekend order (`ARM.md` §12 rule 1). That covers connecting, payload and TCP, watchdog, lag measurement, clock offset, camera-to-robot calibration, a dry run of the mirror motion without a ball, bounce runs, stop handling, and per-cycle logging (`ARM.md` §12 rule 7).
- R19. The camera-bar-to-robot-base calibration procedure is rehearsed end to end at home, as far as possible without the arm, so it takes a known, bounded time in the lab.
  - **Note (2026-12-14):** if the transform is fitted from points the arm touches (a rigid SVD/Kabsch fit), use more than four points spread over the bounce volume and report the fit residual, so a bad touch shows. Decide what touches the points: the Hand-E fingertips before the paddle is grasped, or a marked point on the paddle after.

**Lab-owner prerequisites**

- R20. Before the weekend, the lab owner provides the values for `ARM.md` §2: software version (PolyScope 5 or X), Remote Control and services, safety limits and checksum, installed URCaps, network settings, and mounting.
  - **Gripper (added 2026-12-14; it is a Robotiq Hand-E).** The manual answers force (20–185 N), mass, TCP and power loss (a brake holds the grip). Still ask: which fingertips are fitted (stock flat NBR or others), with a photo; whether we may hold a paddle handle with them; how it is opened and closed from a script (Robotiq URCap installed? its version); the grip force setting they allow; **whether their setup uses the gripper's emergency auto-release** (it can open the fingers after an e-stop, which would drop the paddle); and the payload and TCP entries already saved for it.
- R21. If the arm runs PolyScope X, the External Control URCap is installed by the lab owner before the weekend. The project never installs or changes URCaps itself (`ARM.md` §7.1, §12 rule 2).

**Lab weekend**

- R22. On Saturday the team does the following, using only URSim-cleared scripts:
  - Fill any remaining `ARM.md` §2 values.
  - Grasp the paddle by its handle as rehearsed in the mock grip (R10). Set payload (gripper + paddle: ~1.24 kg, centre of mass ~86 mm out along the tool axis, from the measured paddle) and the TCP at the face centre (~296 mm out along the tool axis, half the blade thickness off it along the fingers' closing axis).
  - Measure the face tilt with the cameras. Run the mirror motion (driven by a recorded ball flight) and the largest trims without a ball, then measure the tilt again. If it moved, stop and fix the grasp before any ball.
    - **Threshold (sim, 2026-12-14):** the face must be within **0.5° per axis** of what the controller assumes. Up to 0.5° the drop set passes as well as with a level face (83%); at 1° it loses 6 points to walk-offs. Level the grasp, or enter the measured tilt in the TCP orientation (the second way is a suggestion, not yet tried). `sim/results/20261214-015554-hande-face-tilt`. Measured with the rhythm controller; the sim's third pass re-checks it.
    - **Mirror law (sim third pass, 2026-12-14): within 1° per axis.** 99.0 / 98.5 / 99.0 / 98.5% at 0 / 0.25 / 0.5 / 1°, so 1° costs nothing (larger tilts not tested). Keeping the first commitment after a drop level is what removed the tilt's cost. `sim/results/20261214-042846-hande-face-tilt-mirror`.
  - Connect at low speed.
  - Measure servoJ lag from `target_q` vs `actual_q`.
    - **This sets the mirror's look-ahead (2026-12-14).** Measure it with the servoJ settings (lookahead, gain) the bounce runs will use, on a motion like the mirror's, repeated enough times to give its spread. Fit with `sim/command_path.fit_from_log`.
    - **Accuracy needed (sim third pass, 2026-12-14): the assumed lag may be up to 20 ms short or 10 ms long** (pass rate within 5 points of 98.5%; 10–20 ms short passed 200/200, 20 ms long 93%). So if the measurement has a spread, round down. Dead-time jitter matters more: ±10 ms of it drops the nominal set to 81.5%, so measure the jitter too. `sim/results/20261214-040914-mirror-lagerr-n200-levelfirst`.
  - Estimate the offset between the robot's clock and the laptop's clock.
  - Calibrate the camera bar to the robot base.
  - Run the dry mirror motion without a ball while logging `speed_scaling`.
- R23. On Saturday night the team fits the sim's command-path model to Saturday's logs, re-runs the R15 sweep at the measured values, and chooses the parameter set.
  - **Add the joint acceleration (UR10e, 2026-12-14).** The sim's 40 rad/s² clamp is a placeholder, and on the UR10e the nominal set goes from 200/200 at 40 rad/s² to 162/200 at 20 and 8/200 at 10. Fit the largest joint acceleration servoJ actually delivers from Saturday's `actual_q` logs (with the gripper and paddle on), set `qdd_max` to it, and re-run before choosing a set. If it is well below 20 rad/s², the mirror's commands need smoothing first (`sim/README.md`, UR10e section 4).
- R24. On Sunday the runs step up from single drops to short runs to the 10 s goal. Every run is logged per `ARM.md` §12 rule 7 and filmed.
  - **Moot (2026-12-14): the release timing below.** It measured how well a drop has to match the running stroke's phase. The mirror law has no phase of its own and follows the ball from the moment it is seen, so a timed release is not needed. A drop height of at least the target apex (R15) still applies if the low drop fails. Kept as history:
  - **Release timing (sim, 2026-12-14; your decision whether to adopt):**
    - A drop timed to the stroke, on a cue at the right phase, lifts the nominal drop set from 77% (any moment) to 92% (on time).
    - **A release-time sd of 60 ms** keeps it within 5 points (89.5%).
    - A cue timed for a 25 cm drop, with drops from 22–28 cm, gives 96.5% on time, and stays within 5 points up to an sd of 30 ms. It leaves out the low drop.
    - Adopting it changes the Success Criteria wording "a ball dropped by hand onto the running stroke".
    - `sim/results/20261214-015336-hande-release-timing`.
- R25. Protective stops are counted against the `ARM.md` §6 budget throughout the weekend, so the weekend never reaches error 163.

**Specs**

- R26. `CAMERAS.md` is the fixed reference for the B0332 and records R2's measured values. `ARM.md` records the fixed-camera decision and points to this plan.

### Key Flows

- F1. Home stages, each closed by a pass/fail gate
  - **Trigger:** Cameras in hand, and the lab weekend not yet run.
  - **Steps:**
    1. Connectivity check (R1). The user runs this step first.
    2. Camera characterization (R2–R4).
    3. Rig, calibration and tracking (R5–R9).
    4. Paddle build and physics measurement (R10, R11).
    5. Controller in sim (R12–R16).
    6. Live pipeline and URSim rehearsal (R17–R19).
  - **Parallel work:** The sim stage can start with placeholder physics and be refit when R11 lands. The lab-owner request (R20, R21) goes out in week 1, because R18 needs the version.
  - **Outcome:** Every gate passes before the weekend. A gate that cannot pass is a reason to revise this plan, not to carry the problem into the lab.
  - **Covered by:** R1–R21
- F2. Lab weekend
  - **Trigger:** All F1 gates pass and the lab owner has answered R20.
  - **Steps:** Saturday measures and calibrates (R22). Saturday night refits the sim and picks parameters (R23). Sunday ramps to the 10 s run (R24). Stops are counted throughout (R25).
  - **Outcome:** A logged, filmed run of 10 s or more, plus the measured lag, clock offset and calibration, kept for later sessions.
  - **Covered by:** R22–R25

```mermaid
flowchart TB
  S1[1. Camera connectivity] --> S2[2. Camera characterization]
  S2 --> S3[3. Rig, calibration, tracking]
  S3 --> S4[4. Paddle build and physics]
  S2 --> S5[5. Controller in MuJoCo]
  S4 -->|refit physics| S5
  S5 --> S6[6. Live pipeline + URSim rehearsal]
  S3 --> S6
  L[Lab-owner answers, week 1] --> S6
  S6 --> SAT[Saturday: measure and calibrate]
  SAT --> NIGHT[Saturday night: refit sim, pick parameters]
  NIGHT --> SUN[Sunday: ramp to 10 s]
```

### Acceptance Examples

- AE1. **Covers R12, R13.** (Rewritten 2026-12-14 for the mirror law; the rhythm version is superseded.)
  - **Given:** a ball falling toward the paddle, with no clock or schedule running.
  - **When:** its predicted height, one arm lag ahead, comes down toward `z_nom`.
  - **Then:** the paddle is already rising, at about α times the ball's speed, and meets it at `z_nom`. As the ball climbs again, the paddle sinks.
- AE6. **Covers R12.** (Added 2026-12-14. AE4 and AE5 are in the sim plan, which shares this ID space.)
  - **Given:** a bounce whose apex is lower than the 25 cm target, for example the first bounce after a low drop.
  - **When:** the ball falls toward the paddle.
  - **Then:** the energy term raises α, the hit is firmer, and the apex returns toward 25 cm within a few bounces.
- AE2. **Covers R4, R8.**
  - **Given:** free-running cameras.
  - **When:** tracking misses its accuracy gate and the error follows the timing offset between the cameras.
  - **Then:** hardware-triggered sync moves into scope. Otherwise it stays deferred.
- AE3. **Covers R18, R20, R21.**
  - **Given:** the lab owner has not provided the software version, or the arm runs PolyScope X without the External Control URCap.
  - **When:** the weekend approaches.
  - **Then:** no code runs on the arm until the URSim rehearsal has passed at the matching version and the URCap is installed by the lab owner.

### Success Criteria

- The lab weekend ends with a filmed, logged run where a ball dropped by hand onto the paddle keeps bouncing for at least 10 s with no human contact. Its apex is roughly 20–30 cm.
- Every F1 gate has passed before the weekend starts.
- The weekend log set contains the measured servoJ lag, clock offset, camera-to-robot transform and every run's per-cycle data.

### Scope Boundaries

**Deferred for later**

- Hardware-triggered camera sync, unless AE2's condition is met.
- Bounce-height control and runs much longer than 10 s.
- Starting from a thrown ball.
- IR lighting as an alternative to the white-ball setup.

**Outside this plan**

- Cameras mounted on the arm or paddle.
- A full-workspace planner that chases the ball anywhere in reach.
- A rhythmic (steady-stroke) controller. It was dropped on 2026-12-14 (Key Decisions). Its sim code stays only as history and as a baseline for comparison.
- Any change to the lab arm's safety configuration, network or URCaps (`ARM.md` §12 rule 2).
- Setting up a real-time Linux kernel.

### Dependencies / Assumptions

- Lab access is one weekend, with 2–4 weeks at home starting 2026-12-09.
- The Windows laptop is x86-64, so URSim runs natively (`ARM.md` §13). It is the only machine taken to the lab, running cameras, tracker and the 500 Hz loop together.
- The lab allows a camera bar on stands, a backdrop and lights next to the arm, with mains power.
- The B0332's 1 m default cable may not reach from the bar to the laptop. Arducam offers 2, 3 and 5 m cables (`CAMERAS.md`).
- The ball is a standard 40 mm white ping-pong ball.
- A standard flat paddle is used (straight handle preferred), held by the lab's two-finger gripper. No paddle part is fabricated, unless the tilt test calls for a handle sleeve (R10).
- Hexa-Bouncer (`~/localdev/Hexa-Bouncer`) is reference only.

### Outstanding Questions

**Resolve Before Planning**

- None.

**Deferred to Planning**

- The tracking accuracy gate for R8, derived from the controller's tolerance in sim. **Answered (2026-12-14):** impact time within ±10 ms at ~17 frames / ~195 ms before impact; position within 10–20 mm (see R8).
- Stroke frequency, amplitude and paddle curvature for R12, and the width of the timing band the rhythm can absorb. **Answered (2026-12-14):** 2.215 Hz, 29.7 mm (e 0.85; 35.8 mm at e 0.75, 27.0 mm at 0.92), curvature Rc 1.0–2.0 m (2.0 m recommended; 0.6 m is worse than flat), timing band −150 … +92 ms (see R12, R15). **Curvature superseded (2026-12-14):** the paddle is a standard flat one; the flat cells of the sweep apply. **Rhythm dropped (2026-12-14):** the stroke numbers no longer apply.
- The mirror law's α0 and energy gain, `z_nom`, the ease-in from rest on the first fall, and how much lag error it tolerates (R12, R13, R15). **Answered (2026-12-14, sim third pass):** α0 0.099, energy gain 0.6/m, `z_nom` at the working point, α eased in over the first fall; assumed lag 20 ms short to 10 ms long (see R12, R22).
- Which camera mode to run (1280×800 or 640×400), and where the bar stands and how far away.
- How each frame's capture time is taken on Windows (driver sample time vs arrival time), and whether the two cameras need separate USB controllers. **Answered (2026-12-17):** arrival time. OpenCV's DirectShow backend has no sample time, and Windows hands the frames over on a 16 ms tick, so the stamps run 0–12 ms late (standard deviation ~3 ms; CAMERAS.md §4, timestamp row). On the laptop each camera has its own USB controller and both run at the full 120.6 fps at 800×600; on the Mac both also ran at full rate through one hub.
- The delay and restitution ranges for the R15 sweep. **Answered (2026-12-14):** total lag 10–120 ms (dead-time share 0.3–0.8), e_n 0.75–0.92, e_t 0.6–1.0, Cd ±20% (see R15).
- How to rehearse the camera-to-robot calibration (R19) without the arm.
- What the run script does when protective stops recur during the weekend (R25).

### Sources / Research

- `ARM.md`: the arm reference. §2 lab values, §5 flange and payload, §6 protective-stop budget, §7.2 servoJ, §10 simulation layers, §12 hard rules.
- `CAMERAS.md`: the B0332 reference.
- `docs/papers/A_ping-pong_ball_catching_and_juggling_robot_A_real-time_framework_for_vision_guided_acting_of_an_industrial_robot_arm.pdf` (Rapp 2011):
  - Setup: two synchronized 60 Hz grayscale cameras, world-fixed, and a KUKA KR5.
  - Results: 98 of 100 throws kept airborne, and endurance runs of 43, 46 and 55 min that each ended when the cameras desynchronized.
  - Model: a drag-and-Magnus flight model, needed for catching but not for juggling.
  - Adopted (2026-12-13 review): dark racket (R7), centre-only undistortion (R7), prediction-error-vs-frames evaluation (R8), reflection-law tilt and an integral term on impact position (R13 stages 3–4), one commitment per bounce (R13), low-energy drop case (R15).
  - Not adopted for now: the unscented Kalman filter and the drag/Magnus model. Strike-each-bounce timing from a pre-measured delay `T0` is now the fallback to the mirror law (2026-12-14, R12).
- Outside draft "Steps 3–4" (pasted 2026-12-14): a Kalman filter, a mirror-law juggler, a noise sweep and a live ZMQ bridge. Reviewed and not adopted; the reasons are in the sim plan's Sources. Kept: the R17 design notes and the R19 note. **Its mirror law was adopted later the same day (user, 2026-12-14), without the rest of the draft.** Its Kalman filter, MuJoCo contact setting and lag-free arm still aren't used.
- `docs/papers/mathematics-12-01634.pdf` (Ji et al. 2024): two 250 fps monochrome cameras 1 m above the robot, a white 40 mm ball, paddle restitution k = −0.95 on aluminium, and detection time cut from 20 ms to 2 ms with a dynamic ROI.
- Mirror law for paddle juggling, with its energy term: Buehler, Koditschek and Kindlmann's juggling work (early 1990s), as summarized in a note the user pasted on 2026-12-14. The papers haven't been read in this project, so the sim's third pass should check the law and its stability conditions against the original.
- Reist and D'Andrea, "Design and Analysis of a Blind Juggling Robot", IEEE Transactions on Robotics, 2012: paddle curvature and paddle acceleration at impact give open-loop stable juggling with no sensors. Overview: https://spectrum.ieee.org/juggling-robots-get-fancier This was the basis of the dropped rhythm.
- Ploeger and Peters survey, https://arxiv.org/pdf/2207.01414.pdf: open-loop paddle-juggling stability from decelerating during the upstroke and from a parabolic paddle.
- Hexa-Bouncer (`~/localdev/Hexa-Bouncer`, `Unity/MachineSimulator/Assets/MachineSimulator/`):
  - Ball detection uses orange BGR ratio gates (`Constants.cs`).
  - The cameras were mounted on the end-effector (`TODO.cs:188`).
  - A shared USB 3.0 bus could not carry two 120 fps streams, and frames stalled for 70 ms (`TODO.cs:127-160`).
  - "No PID (open loop) seems better" (`TODO.cs:390`).
  - Control is reactive, with a scheduled strike. The plate rests. Every frame it predicts the time to impact (`Controlling/TimeUntilNextImpact.cs`) and fires a fixed up-and-down strike once that time drops below half the strike's duration plus 15 ms (`Controlling/Controller.cs:78-81`, `:127`). This is the fallback to the mirror law (R12).
