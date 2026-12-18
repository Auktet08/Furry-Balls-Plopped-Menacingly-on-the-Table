# Measurements to verify

**Status (2026-12-17): nothing about the real arm or the real cell has been verified.** No check has been run on the
real Lite 6, and every frame, dimension, offset, mass and placement in the code comes from the cell CAD, a datasheet,
a third-party figure or a guess. The user is going through them by hand. Until a row below says "measured", treat its
value as unverified, and don't describe any simulation result as true of the real arm.

How to close a row: measure, change the value where the row says it lives, and write the date, the method and the
measured value in the Status column. Where two sources disagree, the measurement decides; don't pick one in code
before then.

## Frames

| What | Value in the code | Where | Status |
|---|---|---|---|
| Which way the Lite 6's base frame faces in the cell | **Two answers that disagree.** Pick-and-place: base +x points into the case (the base's cable connector faces away from it), the cell drawn turned -90 deg about z. Bounce side: base +y points into the case (the cell frame is taken as the base frame) | `bouncer/pickplace/scene.py` (`CELL_QUAT`, `cell_to_world`) against `workspace_bounds/bounds.yaml` (`frame`, `axes`), which `bouncer/scene.py` (`add_cell`), `bouncer/tools/lite6_check.py` (`start_path_clearance`, the cell check before the first move) and `ControlConfig.face_nominal` rely on | Unverified, conflicting |
| Base origin height on the riser plate | Origin at the bottom of the base as the CAD draws it; the CAD sinks the base 7 mm into the plate, so the real mount face may be up to 7 mm higher | `workspace_bounds/bounds.yaml` (header) | Unverified |

## The cell (from "Finalized Design - Coordinated with Doug Ball (1).STEP")

| What | Value in the code | Where | Status |
|---|---|---|---|
| Vention frame: riser, rails, posts, feet; floor at z = -0.395 m | CAD boxes | `workspace_bounds/bounds.yaml` (`keep_out`, `planes`) and, as a second copy, `bouncer/pickplace/scene.py` (`FRAME`, `FLOOR_Z`) | Unverified; two copies to reconcile once measured |
| Travel plate and its five Z brackets | Plate x -0.403..0.132, y 0.120..0.450, top z -0.362 m (cell frame) | `bouncer/pickplace/scene.py` (`PLATE`, `TRAVEL`); `bounds.yaml` has coarser `travel_support_*` boxes | Unverified; the two differ in detail |
| Pelican iM2975 case position and height | Centre (-0.135, 0.322) m in the cell frame; raised 16.5 mm from where the CAD puts it so its floor touches the plate | `bouncer/pickplace/scene.py` (`CASE`, `CASE_FLOOR_Z`); `bounds.yaml` (`tub`, modelled solid) | Unverified |
| Case lid | Hinged on the far long side, open 110 deg | `bouncer/pickplace/scene.py` (`CASE["lid_open_deg"]`); not in `bounds.yaml` | Unverified |
| Boundary over the right third of the case | A temporary plane at the rim | `bouncer/pickplace/scene.py` (`BOUNDARY`) | A choice, not a measurement |
| Keep-in box for the tool; the transducer holder | Not filled in (`TODO`); holder not placed | `workspace_bounds/bounds.yaml` (`keep_in`, `unplaced`) | Open |

## Pick-and-place: can and gripper

| What | Value in the code | Where | Status |
|---|---|---|---|
| Can size and mass | 58 mm diameter, 156 mm tall, 0.38 kg (third-party figures for a 355 ml Red Bull can) | `bouncer/pickplace/scene.py` (`CAN`) | Unverified |
| Where the can starts and where it goes | Cell (-0.303, 0.220) and (-0.18, 0.24) m | `bouncer/pickplace/scene.py` (`CAN["cell_xy"]`, `PLACE_CELL_XY`) | Placeholders |
| Gripper model and TCP | MuJoCo Menagerie's xArm Gripper (`ufactory_xarm7/hand.xml`) on the Lite 6 flange; TCP 172 mm out (UFACTORY's figure) | `bouncer/pickplace/scene.py` (`build_spec`, `TCP_OFFSET`) | Unverified; which gripper the real arm carries is not decided |
| Payload | Gripper ~0.8 kg (0.75 kg in the model) + can 0.38 kg = ~1.13 kg, against the Lite 6's rated 0.6 kg; the sim does not enforce payload | `bouncer/pickplace/scene.py` (docstring, `check`) | Over the rating; a hardware decision |
| Grip height and approach distances | Pads 130 mm up the can, 120 mm approach, 100 mm lift, up to 30 deg tool lean | `bouncer/pickplace/demo.py` (`PAD_UP`, `APPROACH`, `LIFT`, `MAX_TILT_DEG`) | Chosen in simulation |

## Bounce: paddle, ball and working pose

| What | Value in the code | Where | Status |
|---|---|---|---|
| Paddle dimensions | JOOLA Carbon Control: handle 100 mm, blade 155 mm long, 75 mm radius. Handle 30 x 24 mm and blade 10 mm thick are typical sizes | `bouncer/scene.py` (`PADDLE`), `bouncer/bounce/config.py` (`PhysicsConfig.paddle_radius`) | The racket was chosen by the user (2026-12-18). Retailer listings give it 25.5 to 26 cm overall, 15 to 15.5 cm wide, a handle about 10 cm long, 2.0 mm sponge. JOOLA publishes no spec sheet. The handle's cross-section and the blade's thickness and outline aren't published: measure them |
| Paddle mount | The handle lies along link6's +x side, pointing back towards link5. The blade's bottom edge is level with the flange face, so the face centre is 55.6 mm off the tool axis and 77.5 mm past the flange | `bouncer/scene.py` (`MOUNT`, `LAYOUT`) | The user's plan (2026-12-18): handle on top of the wrist, held with zip ties, a printed flange mount later. The offset uses link6's 38.6 mm radius from the Menagerie model, not measured. In the model, the handle runs into link5's housing at every joint 6 angle (convex hulls, by up to 17 mm). Zip ties aren't modelled |
| Paddle payload | 0.18 kg, centre of mass at (50.6, 0, 50) mm in the flange frame | `bouncer/scene.py` (`PAYLOAD`), `bouncer/config.py` (`Lite6Config.payload_kg`, `payload_com_mm`), put into the paddle's `Tool` by `bouncer/bounce/paddle.py` | The mass is the retailer figure, which the user accepts (2026-12-18). The user measured the centre of mass at about 150 mm from the end of the handle, 50 mm from the blade's bottom edge. The x offset comes from the mount row above. Zip ties and the future mount aren't counted |
| Working pose | Face centre (0, 0.40, 0.25) m in the base frame, handle at 45 deg | `bouncer/bounce/config.py` (`ControlConfig.face_nominal`, `handle_heading_deg`) | Chosen in simulation; where it lands in the cell depends on the base-frame row above |
| Ball and restitution | 20 mm radius; e_n 0.85 | `bouncer/bounce/config.py` (`ControlConfig.ball_radius`, `PhysicsConfig.e_n`) | e_n is a placeholder until measured on the paddle |
| Ball drag | Cd 0.47 (40 mm, 2.7 g, air 1.2 kg/m³), so kd = rho Cd A / 2m = 0.131 /m. The simulated ball flies with it, and the controller's ball model assumes the same (since 2026-12-18) | `bouncer/bounce/config.py` (`PhysicsConfig.cd`, `ball_mass`, `rho`; `ControlConfig.ball_drag`) | Unmeasured, and the sources disagree. `docs/plans/anipose-setup.md` ("Bounce events") reports the sim within 1.6 mm of the 2026-12-13 taped take 200 ms after release, and real falls at -10.05 m/s², where drag predicts a little under 9.81. The flight check in `docs/history/sim-README-2026-12-15.md` (section on R8-R12) found the sim ball ~5 mm low at 200 ms on the same take: Cd too high, or the desk frame's z axis off vertical. Check on the first 800x600 takes: `bouncer r8-real --pred-drag 0.131` against `--pred-drag 0`; `--set control.ball_drag=0` gives back the gravity-only model |

## The arm

| What | Value in the code | Where | Status |
|---|---|---|---|
| Model kinematics against the real arm (joint zeros and directions) | The Menagerie Lite 6 (from UFACTORY's URDF) | `bouncer/scene.py`; checked by `bouncer lite6-check` | Never run on the real arm |
| The SDK's roll/pitch/yaw convention | Assumed Rz Ry Rx | `bouncer/robot/lite6.py` (docstring, `rpy_to_matrix`) | Assumed; `lite6-check` tests it |
| Joint acceleration the arm follows in Mode 1 | Guard at the datasheet's 20 rad/s² | `bouncer/config.py` (`GuardConfig.qdd_max`) | Unmeasured; `bouncer motion-test --probe` measures it |
| Arm lag | 40 ms assumed | `bouncer/bounce/config.py` (`MirrorConfig.tau_lag`, `ArmResponseConfig.lag`) | Unmeasured; `bouncer fit-lag` fits it |
| Arm IP address | 192.168.1.185 (UFACTORY's factory default) | `bouncer/config.py` (`Lite6Config.ip`) | Set the lab's |

## Cameras

| What | Value in the code | Where | Status |
|---|---|---|---|
| Stereo calibration at 800x600 | None on the development machines (`calib/` is not in git); the 2026-12-13/14 calibrations are 1280x800 and from earlier camera positions | `calib/`, read by `bouncer/vision/stereo.py` | Needs a new calibration once the cameras are mounted |
| Camera-to-base transform | Never fitted | `bouncer fit-transform` -> `calib/tracker_to_base.json` | Open |
| Camera latency in the simulator | 25 ms, against ~40 ms measured glass-to-stamp at 800x600 plus 12-16 ms of pairing wait | `bouncer/bounce/config.py` (`CameraConfig.latency`); CAMERAS.md section 4; simulation level L4 uses 55 ms (`bouncer/bounce/sim/levels.py`, `MEASURED_LATENCY_S`) | Default not updated: the standard drops still draw 10-40 ms. At 55 ms the defaults keep 111/200 in simulation (`docs/control-and-simulation.md`, "Simulation levels") |
