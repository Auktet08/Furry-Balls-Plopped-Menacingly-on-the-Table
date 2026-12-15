# Side demo: MuJoCo path check that rejects a pick when objects are in the way

Started 2026-12-14. A side project for a conversation with the lab manager, and not a gate of the bouncer plan (`2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`). Sim only: nothing here moves the real arm.

**The lab arm is a UR10e, not a UR5e (user, 2026-12-14).** This demo's scripts (`spike/sim_pick.py`, `spike/path_check.py`) still load the Menagerie UR5e model. The UR10e model is now in `third_party/mujoco_menagerie/universal_robots_ur10e/` and `sim/scene.py` shows how it is mounted (its flange is 116.55 mm past wrist 3, not Menagerie's 100 mm). Switching the demo, its reach rings and its pick poses to the UR10e is open; it wasn't done here because the demo was mid-run in another session.

## Goal

Show a practical use of MuJoCo: **check a robot path for collisions before running it.** The deliverable is a few screenshots to send. They don't need to be perfect.

**The object picked is a Red Bull can** (user, 05:00; it replaced the Classico jar). Its size as the cameras measured it: 5.9 cm wide, 17 cm tall (not yet checked with a ruler). "Jar" below, in older notes and in the `jar` keys of `scene.json`, means this object.

**The scenario (user, 2026-12-14):**
1. Jar alone on the table: the path is accepted. The sim picks the jar, lifts it and carries it 25 cm sideways, parallel to the camera bar (until 04:40 the base turned 90° instead; the user changed it so that obstacles stand beside the jar as both cameras see it).
2. Add a **shallow** object beside the jar, in its way: still accepted, with the clearance shown, because the arm carries the jar over it.
3. Swap it for a **tall** object: rejected, and the arm stays home.

The table scene comes from the two cameras; the sim builds the same scene and checks it.

## How to continue in a new session

Start Claude Code in `~/localdev/ur5e-bouncer` and say: *"Continue the path-check demo from `docs/plans/2026-12-14-0120-feat-path-check-demo-plan.md`, starting at Next steps 1."* (Next steps were rewritten at 04:45.) The memory file `path-check-demo-state` points here too.

Running the live demo (three windows; each command in its own Terminal tab, from the repo root):

| Step | Command / action | Expect |
|---|---|---|
| 1. Checker + 3D sim | `.venv/bin/python spike/path_check.py --listen` | A flat "waiting" window and a MuJoCo window with the robot at home. Add `--force` to run rejected paths anyway |
| 2. Detector | `.venv/bin/python spike/scene_detect.py --calib calib/20261214-041644` | "SAM 2 ... ready", camera views, top-down map (robot, reach rings, the jar's move as a red band) |
| 3. Jar | Jar where the iPad lay, `s`, click the jar in camA and camB, SPACE | Accepted; the 3D sim picks the jar and carries it sideways |
| 4. Shallow object | Beside the jar on the red band (to its right seen from behind the cameras, ≥ 6 cm gap), ≲ 5 cm tall, `s`, click jar, `n`, object, SPACE | Accepted, clearance shown |
| 5. Tall object | Swap it for one ≳ 13 cm, same clicks | Rejected |

`b` (background) is only for the live preview now; sending doesn't need it.

Sim-only screenshots (no cameras needed): `.venv/bin/python spike/path_check.py --scene clear|nearby|shallow|blocked --headless`, `--scene blocked --force --headless` (shows the collision), `--compare` (clear and blocked side by side). Each run writes a new `runs/<time>-pathcheck-<scene>/` folder.

## Current state (2026-12-14, 04:45)

### Works
- **Sim path check** (`spike/path_check.py`).
  - The path (since 04:40): home → above the jar → down around it → lift (jar bottom about 15 cm above the table) → carried 25 cm along robot +y (`MOVE_DIST`, `--move-dist`), which is parallel to the camera bar (4.5° off) and away from the robot. The detector's robot frame is built so that +y is perpendicular to the cameras' mean view direction.
  - The check: every 1 cm along the path, the clearance from each arm and gripper collision shape, and from the carried jar, to each obstacle (`mj_geomDistance`). Under 2 cm rejects the path. The end of the move must also be within reach (0.25–0.80 m).
  - The banner names the part that hits, the obstacle, and where along the path it happens.
  - Images look from the cameras' side, so the move runs left to right.
- **Sim presets** (moved for the sideways path; jar at robot (−0.10, 0.40)):
  - clear: accepted.
  - nearby: accepted, 9.8 cm clearance.
  - shallow (a 4 cm book 6 cm beside the can): accepted, 7.0 cm clearance (5.9 cm with the Classico jar).
  - blocked (a 20 cm bottle 9 cm beside the can): rejected at 44% of the move (36% with the Classico jar). Run anyway, the carried can hits the bottle.
  - Images: `runs/20261214-044246-pathcheck-clear`, `-044247-…-nearby`, `-044248-…-shallow`, `-044250-…-blocked`, `-044251-…-blocked-force`. (The 90° turn's images: `runs/20261214-034538/034540/034541-pathcheck-*`.)
- **Detection, version 4 (04:45): clicks + SAM 2, per object** (`scene_detect.py`, `ultralytics` 8.4 + torch 2.15 in `.venv`, weights `models/sam2_t.pt` and `sam2_s.pt`).
  - `s` freezes both frames; the user clicks the jar, then each obstacle, in both cameras (right click = not this). SAM 2 gives one mask per object per camera, about 0.3 s per click on the M2 Pro's GPU.
  - For each object on its own: an occupancy grid from its two masks only gives its centre and height; its mask width in each camera gives its size. Obstacles are sent as squares of side max(width A, width B).
  - Offline on the 04:23–04:26 frames (points placed by hand): Red Bull widths 5.6–5.9 cm in both cameras, Bush's stack 8.5/8.6 cm; edges 10.7 and 10.9 cm apart where version 3 had them touching. End to end through `path_check.py --scene-file`: works.
  - **First live run 04:52–04:57** (`runs/20261214-045230/045418/045715-scene`): the Red Bull read at the same spot within 1 mm in three sends, widths 5.7–5.9 cm, height 17 cm; a book 12.5 cm wide, 5 cm tall, 2.4 cm from it. Not yet checked against a ruler.
- **Live mode.** `path_check.py --listen` checks each scene the detector sends, saves images to `runs/<time>-pathcheck-live/`, and opens the 3D sim of that scene. The 3D sim runs as a separate `mjpython` process and is replaced on each new scene.
- **Calibration in use: `calib/20261214-041644`** (04:16). The bar shifted against the table after the 02:49 session (user, certain; the table is level), so `calib/20261214-024922` no longer applies.
  - 60/60 pairs, verdict ok, board reprojection error 0.10 px.
  - Baseline 700.6 mm (02:49: 701.2 mm). The two cameras didn't move relative to each other: camA→camB rotation 51.75° vs 51.83°, offset within 4 mm.
  - The floor plane in camA's frame differs from 02:49 by about 6°: that is the bar's shift.
  - Desk frame floor residual 0.68 mm (13 corners). camA at (0.36, −0.61, 0.27) m, camB at (−0.34, −0.68, 0.28) m from the iPad centre.
  - Recorded in `CAMERAS.md`.
  - The 02:49 session (66/66 pairs, 0.12 px, baseline 701.2 mm, floor residual 0.35 mm) was used for every live send at 03:39–03:53.
- **Camera order** is unchanged: same USB ports, checked by the user in `cam_check`.

### Live detection history
**Version 3 + hole fill and gap bridging (04:23–04:26, `runs/20261214-042359/042455/042605-scene`, calibration 041644).** Heights were right (Red Bull 17 cm, book 6 cm, Bush's stack 18 cm), but the distances between objects were wrong (user): shadows on the whiteboard counted as foreground, and the shared grid stretched footprints (Red Bull 8 × 19 cm). The tall stack's box reached the jar, so a finger hit it on the way down and the turn was never tested.

**Version 3 (03:47–03:53, calibration 024922)** read objects too small and too short. Data from the 7 sends, in `runs/20261214-0347*`–`0353*-scene/scene.json` plus the checker log:
- The jar read 3–8 cm wide and 5–13 cm tall. It is really 8.1 × 16.5 cm.
- No obstacle read taller than about 12 cm. The tall-object rejection never happened live: every scene with an obstacle on the turn was accepted (3.2–8.7 cm clearance).
- The only two rejections came from an obstacle right beside the jar, hit by a finger on the way down. They didn't come from the turn.
- When someone was in view, the person read as one huge object (up to 1549 cells).

## Issues found (all of them, with evidence)

### Detection
1. **The two cameras' masks combined (an intersection) shrink objects when the masks are incomplete**, and the column-height rule stopped at the first empty cell. Fixed at 04:05 by filling holes inside each mask blob and bridging gaps of up to 2 cells; the 04:23 sends read the right heights.
2. ~~The jar is glass~~: ruled out by the user (the jar used is opaque).
3. **The cameras are low and look across the table almost level** (camA 0.27 m, camB 0.28 m above the iPad since the 04:16 calibration). The user ruled out the dark curtain and the objects as problems. Offline (04:20): raising the cameras would make heights worse, not better (4 cm book: 9 cm now, 13 cm at 0.45 m, 16 cm at 0.60 m), because steeper views put more space above flat objects inside their outlines. The cameras stay where they are (user).
   - Earlier symptom: an obstacle read 6 cm tall (log at 03:39, `runs/20261214-033926-scene`), with the user unsure of its real height.
4. **The shallow camera angle made table projection fragile (version 1, abandoned).**
   - The method projected each blob's bottom edge onto the table. 1 cm of table-height error moved the estimate about 3.5 cm, in a different direction for each camera.
   - Result: the cameras disagreed by more than 5 cm, and the jar showed as orange (unpaired).
5. **Pairing blob centres by triangulation (version 2, abandoned) failed when one object stood behind another.**
   - One camera saw them as a single merged blob (`w37 h27` in the log) whose centre matched nothing.
   - The user pointed out that the objects differ in brightness and are clearly separate from the other camera.
6. **The occupancy grid (version 3, current) over-reads heights when the masks are complete.**
   - Offline test with made-up masks: heights read 1–4 cm high; a wide, flat 4 cm book read 8 cm.
   - The grid also stretches objects along each camera's sight line.
   - Both err toward rejecting, but they make the shallow/tall threshold (about 12–13 cm) marginal.
7. **Shadows count as foreground.** Columns under 5 cm are ignored (`MIN_H`, "min height cm" slider), but big shadows next to objects can still add a few cm.
8. **People or hands in view** become large objects. `s` uses the median of the last 15 frames (about 0.15 s), so everyone must be out of view when it's pressed.
9. **Auto exposure can't be turned off on macOS.** The background is rescaled to each frame's overall brightness. A big lighting change, or a large object entering, can still break the background, and then `b` has to be pressed again.
10. **Only about 69% of the grid's table area is seen by both cameras.** Objects outside that area can't be detected.
    - The end of the 90° turn passes about 18 cm from camB and may leave the area both cameras see.
11. **The table height is assumed, not measured.** The desk frame's z = 0 is the iPad screen, and the table is assumed 1 cm lower (`TABLE_Z = -0.01`, `--table-z`). The grid barely depends on this, but heights do.

### Workflow
12. **The detector window was closed several times mid-demo**, losing the background each time.
13. **`j` (tag the jar) failed silently** when no object was found, and `s` then refused to send.
    - Fixed: `j` is now optional, and `s` takes the object nearest the iPad centre as the jar.
    - Every key's result is also printed to the log.
14. **The first live window was the wrong one.** The user expected the 3D MuJoCo sim and got only the flat image window.
    - Fixed: `--listen` now opens the 3D sim at once, and again for each scene.
15. **The first scene shape was "too simple" (user).** It was a pick only.
    - Changed to pick, lift and turn 90°, carried low enough for a tall object to block it.
    - 290° was tried first, but the user chose 90°.
16. **`--force` applies only from startup.** For the run-anyway collision in live mode, restart the checker with `--force`.

### Geometry (04:20–04:45)
20. **The shared grid stretches footprints along the sight lines even with perfect masks.** Both cameras look from one side, 52–59° apart: an 8 cm can reads 10 × 15–17 cm, and two cans 7 cm apart, one behind the other, merge. This is what made the distances between objects wrong. Raising the cameras or shortening the baseline (an outside suggestion) makes it worse in simulation (27 cm for a 40 cm baseline 65 cm up), and the book then reads 16 cm, over the tall threshold. Handled by version 4's per-object geometry.
21. **Shadows on the whiteboard counted as foreground** in the background-difference masks, stretching footprints further. SAM 2's masks leave them out.
22. **SAM 2 prompted with boxes from the shared grid failed when one object hid another** from one camera (04:26 scene): both boxes landed on the front object. Clicks fixed it: a click on the visible sliver of the hidden can gave its own mask.
23. **An object one camera barely sees is less certain.** In the 04:26 scene camA saw only the Red Bull's lid and a strip; its centre moved 1.9 cm from the earlier scenes (if the can wasn't moved), and its width comes from camB only.
24. **Short objects (the book) get their footprint from the mask width, not the grid**, and a wide flat object's width depends on how it's turned. It matters little: the jar is carried over it.
26. **The sim jar was always the 8.1 cm Classico jar** while the real stand-in is a 5.9 cm Red Bull can, so the sim put the jar 1.1 cm closer to everything than it was. At 04:57 a book 2.4 cm from the can (measured both from its cells and its width) was shown touching and rejected at the start of the lift (1.3 cm < 2 cm). Fixed at 05:00: `path_check.py` takes the can's size from the scene (larger camera width, height); the same scene is then accepted with 2.4 cm clearance (`runs/20261214-045941-pathcheck-file`). The presets' default is now the Red Bull can too (5.9 × 17 cm, `JAR_D`, `JAR_H`), and banners, the click window and the terminal say "can".
27. **An object standing on the book was not handled** (04:58): clicked alone, its own grid never reached the table, so it wasn't sent. Fixed at 05:10: a per-object column may start at its lowest occupied cell; only the object's base columns count (from the table if it stands on the table, exactly as before; else within 2 cm of its low end); an obstacle whose centre is over a lower obstacle's footprint rests on it. First try counted all columns and moved a half-hidden can's centre by 6 cm; caught and fixed before use. Checks: the 04:52–04:57 real scenes and the 04:26 half-hidden can give the same results as before to the millimetre; simulated Bush's can (8.6 × 11 cm) on a 4 cm book: sent as its own box at 6–16 cm resting on the book, rejected on the sideways move; side by side, nothing stacks. Not yet run live (user: book left in place from the 04:57 run as the reference).
25. **Masked SIFT triangulation (option C of an outside suggestion) found too few matches** (0–22 per object; the views are 52° apart): a cross-check only. Where it worked it agreed: the Bush's label points sat about one can radius in front of the per-object centre.

### Setup and data
17. **The camera boards are now mounted upright**, so `cams.ROTATE_180 = False` from 2026-12-14. Takes and calibrations from before then were recorded rotated (`CAMERAS.md`).
18. **The old calibration `calib/20261213-161233` no longer applies.** The cameras were re-arranged, toed in, with a 711 mm baseline.
19. **About 50 test folders in `runs/20261214-0*`** from this session are kept, under the keep-recorded-data rule. None are deleted without an explicit request.

## Next steps (simplest first; add complexity only after a shown failure)

Rewritten at 04:45. The earlier steps (save what the detector sees, fill the masks, recalibrate) are done; changing the scene or raising the cameras is off the table (user).

1. **Run the scenario live with version 4** (user): jar alone; a book beside it on the red band; the book swapped for a tall object. Click the jar first each time.
2. **Check against measurements:** the Red Bull's and the stack's real diameters and heights, the book's thickness, and the real centre-to-centre distances, against what the terminal prints for each send.
3. **Only if a verdict is wrong:**
   - Wrong size from a half-hidden object: take its width from the camera that sees it fully (already the max), and move it so both cameras see it.
   - Wrong book footprint: project the book's mask onto the table plane for flat objects.
   - Try `--sam sam2_s.pt` if masks are ragged.

## Files

- `spike/path_check.py`: plan, check, act and show.
  - Presets, `--listen`, `--scene-file`, `--force`, `--compare`, `--move-dist`.
  - Constants: `MOVE_DIST = 0.25`, `MOVE_DIR` = robot +y, `sp.LIFT_ABOVE = 0.115`, clearance 0.02 m.
- `spike/scene_detect.py`: click + SAM 2 per-object detector (`ClickSegmenter`, `object_geometry`, `build_scene_sam`), live background-difference preview, map with the move band, UDP sends to port 5007.
- `models/sam2_t.pt`, `models/sam2_s.pt`: SAM 2 weights (Ultralytics).
- `spike/sim_pick.py`: `build_model(..., obstacles=())` added. Its old `--demo` still picks.
- `spike/cams.py`: `ROTATE_180 = False`.
- Docs:
  - `spike/README.md` sections "Path check demo" and "Scene detection (cameras)".
  - `CAMERAS.md` (re-arrangement and new calibration).
