# ARM.md: UR10e (Universal Robots e-Series) reference

> **Update 2026-12-16: the arm is now a UFACTORY Lite 6.** Sections 1–13 below still describe the UR10e and have
> not been rewritten. The Lite 6 facts gathered so far, and the open decision on how the paddle attaches to its
> flange, are in [§14](#14-ufactory-lite-6-paddle-attachment-open-revisit). The sim's Lite 6 model and results are in `docs/control-and-simulation.md`, "Lite 6".

This is the fixed reference on the arm for the ping-pong bouncer project. The lab arm is a **UR10e**. The goal is a ping-pong ball bounced on a paddle held at the UR10e tool flange for 10+ seconds. Two world-fixed Arducam B0332 global-shutter cameras give the feedback (see `CAMERAS.md`) and a Python control loop drives the arm.

- **What this file is:** facts about the arm, how to command it, how to simulate it, and the arm-side facts that sensing depends on. Each fact cites a local manual. Agents should read it before writing any code that talks to the robot.
- **Names:** the project directory (`ur5e-bouncer`) and some file names still say `ur5e` because the project started on the assumption of a UR5e. The paths stay as they are; the arm facts in this file are for the UR10e.
- **What it is not:** a plan. Feasibility numbers, controller design, camera selection and lab procedures go in plan docs elsewhere. The current plan is `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`; camera facts are in `CAMERAS.md`.
- **Verified:** 2026-12-14 against the UR10e User Manual for PolyScope 5.26 (711-039-00), the UR10e User Manual for PolyScope X 10.15 (718-688-00), the UR10e datasheet (November 2026), UR's ROS2 description `config/ur10e/*.yaml` and Menagerie `universal_robots_ur10e`. Software-only sources (SD, SDX, HB, RTDE, DB, RC, CI, URTDE) were checked 2026-12-09; they do not depend on the robot model.
- **Stack this file assumes:** Python + `ur_rtde` for the control loop. Simulation is MuJoCo (tuning) plus URSim in Docker (checking commands before they reach the controller).
- **Machines:** simulation runs on a **Windows laptop** (Docker Desktop + WSL2 for URSim). The Mac is for editing.
- **Lab-specific values:** the arm is a **shared lab arm**. Its software version, safety limits and network settings are owned by the lab and are recorded in §2. Values in that table override UR defaults quoted elsewhere in this file.

---

## 1. Sources and how to cite them

All files live in `docs/manuals/`. Citations below use the keys in this table. Page numbers are the **printed** page numbers, so add the offset to get the PDF page.

| Key | File | Contents | PDF page = printed + |
|---|---|---|---|
| UM | `UR10e_User_Manual_PS5_SW5.26.pdf` (249 pp; UR 711-039-00) | Hardware, mounting, safety system, payload, stopping data | −3 |
| UMX | `UR10e_User_Manual_PolyScopeX_SW10.15.pdf` (240 pp; UR 718-688-00) | Same as UM, for PolyScope X | −2 |
| HB | `eSeries_Software_Handbook_PS5_SW5.26.pdf` (257 pp) | PolyScope 5 software: remote control, security, services | 0 |
| SD | `URScript_Directory_PS5_SW5.26.pdf` (183 pp) | URScript reference (UR now calls it the "Script Directory") | +13 |
| SDX | `URScript_Directory_PolyScopeX_SW10.15.pdf` | URScript reference for PolyScope X | n/a |
| DS | `UR10e_Datasheet_2026-11.pdf` (1 p) | UR10e technical specification, "Updated November 2026" | n/a |
| ROSD | `rosd/ur10e_default_kinematics.yaml`, `rosd/ur10e_joint_limits.yaml`, `rosd/ur10e_physical_parameters.yaml` | Local copies of UR's ROS2 description `config/ur10e/*.yaml` (rolling branch) | n/a |
| HANDE | `Hand-E_Manual_UniversalRobots_PDF_20240402.pdf` (Robotiq) | Hand-E gripper: dimensions, TCP, mass, forces, registers | 0 |
| CIP / CIR | `ClientInterfaces_Primary.pdf`, `ClientInterfaces_Realtime.pdf`, `Client_Interfaces_1.1.3.xlsx` | Byte layouts of the primary and real-time (30003) state streams | n/a |
| DBP | `DashboardServer_e-Series_2022.pdf` | Dashboard command list (2022) | n/a |
| RTDE | `web/RTDE_Guide.html` | RTDE protocol and full field tables, with "introduced in version" notes | n/a |
| DB | `web/Dashboard_Server_Guide.html` | Current Dashboard Server reference | n/a |
| RC | `web/Remote_Control_via_TCPIP.html` | Port and frequency table, local vs remote mode | n/a |
| CI | `web/Overview_of_Client_Interfaces.html` | All interfaces and reserved ports | n/a |

Online sources (some have local copies, noted per item):

- **URTDE:** ur_rtde docs at https://sdurobotics.gitlab.io/ur_rtde/. API reference at `pages/reference/api.html`; setup at `pages/getting_started/environment_setup.html`. PyPI `ur-rtde` 1.6.6.
- **ROSD:** UR's official robot description, https://github.com/UniversalRobots/Universal_Robots_ROS2_Description (`config/ur10e/*.yaml`). Local copies are in `docs/manuals/rosd/` (see table).
- **MJ:** MuJoCo Menagerie UR10e model, https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur10e (BSD-3). Local copy: `third_party/mujoco_menagerie/universal_robots_ur10e/`.
- **URSIM:** URSim Docker image, https://hub.docker.com/r/universalrobots/ursim_e-series.
- **Latest manuals:** UR keeps stable redirects to the newest manuals: `https://www.universal-robots.com/manuals/latest/en/pdf/ps5/ur10e/` and `.../ps5/script-directory/`. Use them to refresh `docs/manuals/` when UR releases a new version. The PolyScope X UR10e manual has no such redirect that was found; it came from `https://www.universal-robots.com/manuals/EN/PDF/SW10_15/user-manual-UR10e-PolyX-PDF_online/718-688-00_UR10e_User_Manual_PolyScopeX_en_Global.pdf`.
- **Superseded UR5e sources (kept for history, do not cite for hardware):** `UR5e_User_Manual_PS5_SW5.26.pdf`, `UR5e_User_Manual_PolyScopeX_SW10.15.pdf`, `UR5e_Datasheet_2026-11.pdf`, ROSD `config/ur5e/`, Menagerie `universal_robots_ur5e`.
- **Original project:** `~/localdev/Hexa-Bouncer` (T-Kuhn). The original hexapod bouncer, kept as read-only reference.

How to search the PDFs: `pdftotext -layout <file>.pdf -` and grep. Section numbers are stable within a software version.

---

## 2. Lab-specific values (fill in; these override everything else)

The arm is shared. Its owner controls the software version, safety configuration and network. **Do not assume the UR defaults in this file apply until a row below is filled in.** Read the values from the teach pendant, or with the Dashboard `PolyscopeVersion`, `robotmode` and `safetystatus` commands.

| Item | Value | How to read it |
|---|---|---|
| Software (PolyScope 5.x or PolyScope X 10.x) | _?_ | Dashboard `PolyscopeVersion`; About dialog |
| Robot serial / hostname | _?_ | About dialog; hostname is `ur-<serial>` [SD §2 p.2] |
| Robot IP / subnet, PC IP | _?_ | Settings → System → Network |
| Remote Control feature enabled? | _?_ | Settings → System → Remote Control [HB p.245] |
| Services enabled (Primary, Secondary, Real-time, RTDE, Dashboard) | _?_ | Settings → Security → Services [HB p.254] |
| Inbound subnet restriction / blocked ports | _?_ | Settings → Security → General [HB p.251] |
| Payload variant: 10 kg or 12.5 kg | _?_ | Label on the robot arm [UM §9.1 p.97]; model digit of the serial number [UM §20.1 p.231] |
| Safety checksum | _?_ | Top-right of PolyScope [UM §10.3.2 p.125–126] |
| Safety preset or custom; Normal limits: power, momentum, stopping time, stopping distance, tool speed, tool force, elbow speed, elbow force | _?_ | Installation → Safety → Robot Limits [UM §10.3.5 p.128–130] |
| Reduced-mode limits and what triggers Reduced (plane or input) | _?_ | Same screen [UM §10.2.5 p.121] |
| Joint position / speed limits (if customized) | _?_ | Safety → Joint Limits [UM p.132–133] |
| Safety planes / tool orientation restrictions | _?_ | Safety → Planes, Tool Direction [UM §10.4 p.135+] |
| Payload Range safety limit (PolyScope X only) | _?_ | Application → Safety → Payload Range [UMX §10.15 p.157–158] |
| Motion version (1 or 2) | _?_ | Installation tab; `motion_version_get()` [SD §14 p.25] |
| Installed URCaps (e.g. External Control) | _?_ | Settings → System → URCaps |
| Mounting (floor/table/wall, angle) | _?_ | Installation → General → Mounting |
| Active payload mass / CoG / inertia, TCP offset | _?_ | Installation → General → Payload, TCP |
| Who to ask about changes | _?_ | — |

UR does **not publish** the factory-default safety limit numbers in the public manuals. They exist only on the Factory Presets slider in PolyScope (Most Restricted ↔ Least Restricted) [UM p.128]. Read them from URSim or from the lab arm.

---

## 3. Hardware at a glance

| Property | Value | Source |
|---|---|---|
| Payload | 12.5 kg rated on current UR10e arms; **10 kg on arms built before the May 2021 upgrade** (check the label, §2). Rating drops as the CoG offset grows, see §5 | DS; UM §3.1 p.18, §9.1 p.97; UM §20.1 p.231 |
| Reach | 1300 mm from the base joint | DS; UM §6.4 p.50 |
| DOF | 6 rotating joints | DS |
| Max joint speed | **Base and shoulder 120 °/s** (2π/3 ≈ 2.094 rad/s); **elbow and wrists 1–3 180 °/s** (π rad/s) | DS; UM §3.1 p.18; ROSD joint_limits.yaml |
| Max TCP speed | approx. 4 m/s | DS; UM §3.1 p.18 |
| Pose repeatability | ±0.05 mm (ISO 9283). Absolute accuracy is **not** published. | DS; UM §3.1 p.18 |
| Joint working range | ±360°, but **the sources disagree on the elbow** (see below) | DS, UM, UMX, ROSD |
| Max joint torque | 330 Nm on base and shoulder (size-4 joints); 150 Nm on elbow (size 3); 54 Nm on wrists 1–3 (size 2) | ROSD joint_limits.yaml, which cites UR's "max joint torques" article |
| Control loop / system update | 500 Hz (2 ms) | UM §3.1 p.19; RTDE |
| Built-in F/T sensor (at flange) | Range ±100 N / ±10 Nm; precision ±5.0 N / ±0.2 Nm; accuracy ±5.5 N / ±0.5 Nm | DS; UM §3.1 p.18 (accuracy 5.5 N) |
| Arm weight | 33.3 kg incl. cable; footprint Ø190 mm | DS; UM §3.1 p.18 |
| Power | approx. 350 W with a typical program, 615 W max | DS; UM §3.1 p.18 |
| Ambient | 0–50 °C; **above 35 °C the robot may run at reduced speed** | UM §3.1 p.18 |
| IP rating | Arm IP54, control box IP44 | DS |
| Tool flange | EN ISO 9409-1-50-4-M6 | DS; UM §9.2 p.99 |
| Tool I/O | 2 DI, 2 DO, 2 AI; 12/24 V power, 2 A (dual pin) / 1 A (single pin); RS-485; M8 8-pin female connector | DS; UM §3.1 p.18, §9.3 p.100+, §9.3.1 p.102 |
| Control box I/O | 16 DI, 16 DO, 2 AI, 2 AO, 4 quadrature inputs; 24 V 2 A | DS; UM §3.1 p.19 |
| Ethernet | 10–1000 Mb/s | UM §8.3 p.70; DS |
| Safety | PLd Cat 3 (EN ISO 13849-1); "21 configurable safety functions" (UM) vs "23" (DS) | UM §3.1 p.18; DS |

**Known conflict: elbow range.**
- UM (PS5) §3.1 p.18 says "±360° for all joints except Elbow ±160°".
- DS and UMX (§3.1 p.16) say ±360° for all joints.
- ROSD `joint_limits.yaml` limits the elbow to ±180°, and MJ limits it to ±π.
- **Treat the elbow as ±160°**, the most conservative value, and keep motion well inside it. The elbow can't turn further anyway without the arm hitting itself.

---

## 4. Kinematics and dynamics

**Joint order everywhere** (URScript, RTDE, ur_rtde): `[base, shoulder, elbow, wrist1, wrist2, wrist3]` [SD §15.44 p.49].
- ROS names for the same joints: `shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3`.
- Units: rad, rad/s, m, m/s.

**Pose format:** `p[x, y, z, rx, ry, rz]` in metres, where `rx, ry, rz` is a **rotation vector** (axis × angle, radians), not Euler angles [RTDE: actual_TCP_pose]. Convert with care, for example with `scipy.spatial.transform.Rotation.from_rotvec`.

**Nominal DH parameters** (UR10e; ROSD `config/ur10e/default_kinematics.yaml`, local copy `docs/manuals/rosd/ur10e_default_kinematics.yaml`):

| i | joint | d [m] | a [m] | α [rad] |
|---|---|---|---|---|
| 1 | base | 0.1807 | 0 | π/2 |
| 2 | shoulder | 0 | −0.6127 | 0 |
| 3 | elbow | 0 | −0.57155 | 0 |
| 4 | wrist 1 | 0.17415 | 0 | π/2 |
| 5 | wrist 2 | 0.11985 | 0 | −π/2 |
| 6 | wrist 3 | 0.11655 | 0 | 0 |

- **Calibration:** each physical robot ships with its own calibrated kinematics, slightly different from nominal. For accurate hand-eye work, extract the lab arm's calibration (for example with the ROS `ur_calibration` tool) or use the controller's own FK/IK: `get_forward_kin()` / `get_inverse_kin()` [SD §16.13, §16.15 p.60–61].
- **Link masses [kg]** (ROSD physical_parameters.yaml): shoulder 7.369, upper arm 13.051, forearm 3.989, wrist 1 2.1, wrist 2 1.98, wrist 3 0.615. ROSD marks its base mass of 4.0 as possibly incorrect. Menagerie uses different masses (§10).
- **Jacobian:** available on the controller as `get_jacobian(q, tcp)` and `get_jacobian_time_derivative(q, qd, tcp)` [SD §16.17–16.18 p.62].

**Singularities** [UM §6.4–6.4.1 p.50–52]:
- **Inner cylinder:** directly above and below the base. Joints move very fast even when the tool moves slowly. UR says don't work near it.
- **Outer limit:** reaching toward full extension (1300 mm).
- **Wrist alignment:** wrist 2 rotating in the same plane as shoulder, elbow and wrist 1.
- Near any of these, the arm can stop or make sudden fast moves. A paddle working position should sit clear of all three, with margin for the whole stroke.

---

## 5. Tool flange, paddle, payload

> UR10e only. On the Lite 6 the Hand-E is ruled out (over the 600 g payload); see §14 for the paddle attachment.

- **This project (2026-12-14):** the lab arm keeps its two-finger gripper on the flange, and the gripper holds a standard flat paddle by its handle. Nothing of ours bolts to the flange. The payload is gripper + paddle, with the CoG well out from the flange. Grasp and tests: plan R10, R22; gripper questions for the lab owner: R20.
- **The gripper is a Robotiq Hand-E** (Robotiq, *Hand-E Instruction Manual for Universal Robots*, 2024-04-02 [HANDE]):
  - TCP (fingertip ends) 157 mm from the flange; 1.07 kg with coupling, CoG 59 mm out [HANDE §5.1.2, Table 5-1].
  - Fingers close along the gripper's X: 50 mm stroke, grip force 20–185 N, 20–150 mm/s [HANDE §5.2.1].
  - Finger limits: 139 N; 2.65 / 3.74 / 2.00 N·m about X / Y / Z [HANDE §5.2.3].
  - A power-off brake keeps the grip without power [HANDE §5.2.2].
  - An emergency auto-release can open or close the fingers after an e-stop [HANDE §4.3.1, bits rATR/rARD]; it must not open on the paddle.
  - With the paddle (~0.17 kg) the payload is about 1.24 kg with its CoG ~86 mm out (sim estimate; use the measured paddle).
- **Mounting:** ISO 9409-1-50-4-M6 hole pattern. **Do not use M6 bolts that go deeper than 8 mm.** Longer bolts can press on the flange bottom and short-circuit the robot [UM §9.2 p.99]. Use a radially slotted hole for the dowel pin to avoid over-constraining [UM §9.2 p.99].
- **Payload rating vs CoG offset:** rated payload falls as the CoG moves away from the flange. The curve is in UM §9.1 p.98 and runs 0–800 mm, with one line per variant. Read off the graph:
  - 12.5 kg variant: 12.5 kg up to about 100 mm offset, falling to meet the 10 kg line at about 150 mm.
  - 10 kg variant: 10 kg up to about 150 mm; about 8 kg at 350 mm; 5 kg at 800 mm.
  - The gripper + paddle payload (~1.24 kg, CoG ~86 mm) is far inside both lines.
  - The robot copes better with a long CoG offset when the payload sits below the flange [UM §9.1 p.97].
  - UM also warns that the higher payload capacity "can cause the robot to move at reduced speeds and lower acceleration" [UM §9.1 p.97]. Whether that applies to a light payload is not stated.
- **Set payload mass, CoG and inertia correctly.**
  - The controller adjusts accelerations from these values [UM §9.1 p.98].
  - A wrong payload causes robot stops and poor motion [UM §9.4 p.107].
  - Set them in Installation → Payload, or with the Payload Estimation wizard [UM §9.4.1 p.109–110], or in script with `set_target_payload(m, cog, inertia, transition_time)` [SD §16.52 p.73].
  - UM suggests URSim for evaluating accelerations and cycle times with a given payload [UM §9.1 p.98].
  - On PolyScope X the safety configuration can also hold a Payload Range. Its default exceeds the rated capacity, so it does not trip in normal use [UMX §10.15 p.157].
- **TCP:** set the tool centre point to the paddle-face centre so that `actual_TCP_pose` is the paddle pose. Use `set_tcp(pose)` [SD §16.53 p.74] or the Installation TCP screen.
- **Tool connector:** carries power, 2 DI / 2 DO / 2 AI and RS-485 only. It has **no USB or Ethernet**. A camera on the arm needs its own cable dressed along the arm, kept clear of the joints over their whole range.
- **Tool accelerometer:** readable from RTDE as `actual_tool_accelerometer` (VECTOR3D) [RTDE]. Useful for detecting impacts and vibration.
- **Wrench limit:** `tool_wrench_limit_set(frame_offset, Fx..Mz)` caps the forces and torques the robot's motion produces on the tool, and *can slow robot motion* to stay within them [SD §15.53 p.53]. Don't leave one active unknowingly.

---

## 6. Controller software and network interfaces

**Architecture:**
- URControl is the low-level real-time controller on the control-box PC.
- PolyScope, the GUI, is just another client of it [SD §2 p.2].
- External PCs talk to URControl over TCP/IP.

**Ports and rates (e-Series)** [RC; CI]:

| Port | Interface | Rate | Accepts | Notes |
|---|---|---|---|---|
| 29999 | Dashboard Server | on request | text commands | Load/play/stop programs, power, brakes, status [DB] |
| 30001 / 30011 | Primary / primary read-only | 10 Hz | URScript / – | State + messages [CIP] |
| 30002 / 30012 | Secondary / read-only | 10 Hz | URScript / – | Send a `def…end` script here [SD §2] |
| 30003 / 30013 | Real-time / read-only | 500 Hz | URScript / – | Fixed binary state packet [CIR] |
| 30004 | RTDE | up to 500 Hz | registers / I/O | **Use for real-time work** [RTDE] |
| 30020 | Interpreter mode | — | single statements | [SD §13 p.21] |
| 50001–50004 (default) | External Control URCap / ur_rtde reverse | — | — | Robot connects **to the PC** (URTDE default `ur_cap_port=50002`) |

- UR states it **cannot guarantee** the rates on primary, secondary and real-time, because script compilation can take longer than 2 ms. When timing is critical, use RTDE [RC].
- CI lists other ports used internally or reserved: 80, 502, 2222, 7827–7828, 29919, 29998, 30020, 34964, 40000, 40002, 44818, 49152.

**Local vs Remote Control** (PolyScope 5) [HB p.245–246; RC]:
- **Local Control:** the robot rejects external commands. URScript on 30001–30003 is refused and those connections drop. Network power-on and brake release are refused, and so are programs sent over the network.
- **Remote Control:** the teach pendant can't jog (Move tab), start programs, load programs, or use Freedrive.
- To use Remote mode:
  1. Enable the feature in Settings → System → Remote Control.
  2. Switch to Remote in the profile menu.
- The robot starts up in whichever mode it was powered off in.
- Monitoring works in both modes on 30004 (RTDE) and the read-only ports 30011–30013 [RC].

**Services and firewall (PolyScope 5)** [HB p.250–254]:
- **All services are disabled by default** as a security feature. Each one needed must be enabled under Settings → Security → Services, with the admin password.
- An enabled service stays reachable even if its port is blocked.
- An inbound subnet restriction (e.g. `192.168.1.0/24`) can make the robot refuse your PC.
- ur_rtde needs **Primary Client Interface + RTDE** enabled for its default script-upload mode. With the External Control URCap it needs Primary, Secondary, Real-time and RTDE [URTDE environment_setup].

**Dashboard Server (29999)** [DB; DBP]:
- Line-based text commands, such as `power on`, `brake release`, `load <prog.urp>`, `play`, `stop`, `pause`, `robotmode`, `safetystatus`, `programState`, `PolyscopeVersion` and `unlock protective stop`.
- `load`, `play`, `stop` and `pause` work **only in Remote Control**.
- The operational mode can be set with `set operational mode automatic|manual` and `clear operational mode` [UM §10.3.4 p.127].
- **Protective-stop counter:** more than **50 protective stops of the same type on one joint within 8 hours** raises error **163 TOO_FREQUENT_PROTECTIVE_STOPS**, counting codes C153, C157, C158 and C159.
  - After that, the robot must wait at least **5 s** before `unlock protective stop` works. Other protective stops can be unlocked immediately [DB].
  - Aggressive tuning on the real arm will run into this. Do the aggressive tuning in simulation.

**Sending raw URScript (30002)** [SD §2 p.2]:
- The script must start with `def` or `sec` in column 1, have every other line indented, and end with `end` in column 1.
- Read at least 79 bytes from the socket before closing it, or the script may be discarded. Keep sockets open rather than reconnecting.

**Motion version** [SD §14 p.25–26]:
- Applies to `movej`/`movel` only.
- Version 2 is recommended. It smooths acceleration ramps, clamps to hardware limits and changes blending.
- The API exists from PolyScope 5.22. PolyScope X 10.9+ supports only version 2.

---

## 7. Commanding motion from Python (ur_rtde)

### 7.1 How ur_rtde talks to the robot [URTDE]

- **`RTDEControlInterface`:**
  - Uploads its own control script to the robot, then streams commands through RTDE registers.
  - Default mode (**Option 1**) needs the robot in **Remote Control** and needs the Primary + RTDE services enabled.
  - **Option 2** uses the **External Control URCap** (`FLAG_USE_EXT_UR_CAP`). Someone starts a program on the pendant, and the robot connects back to the PC on `ur_cap_port` (default 50002).
  - **On PolyScope X, Option 2 is currently the only option.** If the lab arm runs PolyScope X, the External Control URCap must be installed. Check §2.
- **`RTDEReceiveInterface`:** reads robot state at up to 500 Hz.
- **`RTDEIOInterface`:** sets I/O and registers.
- Constructor: `RTDEControlInterface(hostname, frequency=-1.0, flags=FLAGS_DEFAULT, ur_cap_port=50002, rt_priority=…)`. A frequency of −1 means the robot default: 500 Hz on e-Series.
- **Not thread-safe.** Guard it with a mutex if more than one thread uses it.
- Flags: `FLAG_UPLOAD_SCRIPT`, `FLAG_USE_EXT_UR_CAP`, `FLAG_VERBOSE`, `FLAG_UPPER_RANGE_REGISTERS`, `FLAG_NO_WAIT`, `FLAG_CUSTOM_SCRIPT`, `FLAG_NO_EXT_FT`, `FLAG_DISABLE_REMOTE_CONTROL_CHECK`.
- `FLAG_UPPER_RANGE_REGISTERS` should be checked against the lab's fieldbus use. RTDE reserves registers 0–23 for fieldbus/PLC and 24–47 for external clients [RTDE]. *That the flag switches ur_rtde to the upper range is an inference from its name; check it in the ur_rtde source.*
- **Real-time kernel:** ur_rtde strongly recommends a real-time kernel (PREEMPT_RT on Linux) with an RT priority set on both interfaces. Without one, OS scheduling jitter lands directly in the 2 ms loop.
  - **Windows:** the ur_rtde docs say the Windows NT kernel supports real-time priorities by default. Setting one may require running as Administrator, and Windows uses a different priority range from Linux.
  - **Wheels:** `pip install ur-rtde` has `win_amd64` wheels (1.6.6), so the Windows laptop needs no build step. There are also `macosx_11_0_arm64` and manylinux x86-64 wheels.
  - **macOS:** it has no RT kernel, so expect jitter if the loop runs on a Mac.

### 7.2 Command primitives that matter for bouncing

| Primitive | URScript (SD) | ur_rtde | Meaning |
|---|---|---|---|
| servoJ | `servoj(q, a, v, t=0.002, lookahead_time=0.1, gain=300)` §15.44 p.49–50 | `servoJ(q, speed, accel, time, lookahead_time, gain)` | Online joint-position tracking. Send a new target **every 2 ms**. `a` and `v` are unused. |
| servoL | (script: `get_inverse_kin(x)` + `servoj`) | `servoL(pose, …)` | Same as servoJ, with a Cartesian target |
| speedJ | `speedj(qd, a, t)` §15.48 p.51 | `speedJ(qd, acceleration=0.5, time=0.0)` | Accelerate linearly to joint velocity `qd` (rad/s); `a` is the leading-axis acceleration |
| speedL | `speedl(xd, a, t, aRot)` §15.49 p.51–52 | `speedL(xd, acceleration=0.25, time=0.0)` | Cartesian velocity command |
| stop | `stopj(a)` §15.51 p.52, `stopl(a)` §15.52 p.53 | `servoStop(a=10.0)`, `speedStop(a=10.0)`, `stopJ`, `stopL` | Decelerate to zero. **Always call the matching stop when ending servo/speed mode.** |
| moveJ | `movej(q, a=1.4, v=1.05, t=0, r=0)` §15.29 p.40 | `moveJ(q, speed, accel, async)` | Point-to-point move, trapezoid profile. Use it to reach the start pose, not inside the reflex loop. |
| IK / FK | `get_inverse_kin(x, qnear, …)` §16.15 p.61; `get_forward_kin` §16.13 p.60; `get_inverse_kin_has_solution` §16.16 p.62 | `getInverseKinematics`, `getForwardKinematics` | Runs on the controller with its own kinematics |
| limits check | — | `isPoseWithinSafetyLimits(pose)`, `isJointsWithinSafetyLimits(q)` | Ask the controller before commanding |
| watchdog | `rtde_set_watchdog(var, min_frequency, action='pause')` §18.41 p.121 | `setWatchdog(min_frequency=10.0)` + `kickWatchdog()` | Stops control if updates stop arriving |
| protective stop | `protective_stop()` §16.43 p.70 | `triggerProtectiveStop()` | Software-triggered protective stop |

**servoJ parameters** [SD §15.44]:
- **`gain`:** range [100, 2000]. It acts like a P-term; higher gain means faster reaction.
- **`lookahead_time`:** projects the current position forward with the current velocity. Lower gives faster reaction; higher prevents overshoot.
- **Ranges disagree:** SD gives [0.01, 0.2] s for `lookahead_time`, but URTDE gives [0.03, 0.2] s. **Use ≥ 0.03 s** so both are satisfied.
- **Warning from SD:** high gain or short lookahead time can cause **instability and vibrations**, especially if targets are noisy or updated at a low rate. Feeding raw, noisy vision estimates straight into servoJ targets is exactly that case. Filter or plan the target first.
- **`t`:** the blocking time. 0.002 s means one setpoint per controller cycle.
- **Joint speed caps:** setpoint streams must respect the UR10e's lower base and shoulder limit, **120 °/s (≈ 2.09 rad/s)**, not just the 180 °/s of the elbow and wrists (§3). A step between consecutive 2 ms targets on base or shoulder larger than about 0.0042 rad asks for more than that. Lab joint speed limits may be lower still (§2).
- **How servoJ tracks:** it does **not** pass the target through as-is. The controller's internal filter, set by `gain` and `lookahead_time`, adds lag and smoothing. UR does **not publish** the lag. **Measure it**: log `target_q` (commanded) against `actual_q` over RTDE, in URSim and on the arm.

**Canonical 500 Hz loop** [URTDE servoj_example]:

```python
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface
rtde_c = RTDEControlInterface(ROBOT_IP)      # uploads control script (needs Remote Control)
rtde_r = RTDEReceiveInterface(ROBOT_IP)
dt, lookahead, gain = 0.002, 0.1, 300         # start conservative; tune in sim first
rtde_c.moveJ(Q_START)                         # get to start pose with a normal move
try:
    while running:
        t0 = rtde_c.initPeriod()              # start of 2 ms cycle
        q_target = next_setpoint()            # MUST be cheap; vision runs elsewhere
        rtde_c.servoJ(q_target, 0.0, 0.0, dt, lookahead, gain)
        rtde_c.waitPeriod(t0)                 # sleep+spin to the end of the cycle
finally:
    rtde_c.servoStop()
    rtde_c.stopScript()
```

Keep vision and estimation out of this loop, in another process or in native code. The loop body has to finish well inside 2 ms every cycle.

### 7.3 Speed scaling: the controller can silently slow you down

- The controller's trajectory limiter can scale motion down below what was commanded. This happens when motion nears safety limits, such as stopping-time or stopping-distance limits, which "dynamically reduce" speed so the robot can always stop within them [UM §10.2.3 p.118; p.129].
- It also happens on Reduced mode, the pendant speed slider, or tool wrench limits.
- RTDE exposes `speed_scaling` (trajectory-limiter scaling) and `target_speed_fraction` (the speed slider) [RTDE].
- **For a timing-critical task like bouncing, a scaling below 1.0 means a late paddle.** Log both fields every cycle and treat any value below 1.0 during a stroke as a fault worth flagging.
- `set_safety_mode_transition_hardness(0|1)` chooses a hard or soft transition into Reduced mode and safeguard stop [SD §15.47 p.51].

---

## 8. RTDE essentials [RTDE]

- **Rate:**
  - Outputs come up to 500 Hz on e-Series.
  - The recipe frequency can be set from 1 to 500 Hz; the actual rate is `floor(500/frequency)`.
  - If the controller is short of compute it **skips** packages and sends only the latest.
- **Connection rules:**
  - A client must subscribe to **at least one output** and **read continuously**, or the controller closes the connection when its buffer overflows.
  - Inputs keep their last value. Only **one RTDE client** can control a given input variable at a time, which matters if ur_rtde and your own RTDE client run together.
  - The RTDE service must be enabled to connect from an external PC (§6).
- **Registers:** `input_/output_{int,double}_register_X`, where X 0–23 is fieldbus/PLC and **24–47 is for external RTDE clients**. Bits 64–127 are for external clients.
- **Useful output fields for this project:**
  - `timestamp`: seconds since controller start, on the **controller clock**.
  - `actual_q`, `actual_qd`, `target_q`, `target_qd`, `target_qdd`.
  - `actual_TCP_pose`, `actual_TCP_speed`, `target_TCP_pose`, `target_TCP_speed`.
  - `actual_TCP_acceleration` / `target_TCP_acceleration`: from 5.23 / 10.11.
  - `speed_scaling`, `target_speed_fraction`, `safety_status`, `robot_mode`, `runtime_state`.
  - `actual_execution_time` / `target_execution_time`: controller real-time thread load, in ms.
  - `actual_current`, `actual_current_window`, `actual_current_as_torque`, `joint_temperatures`, `actual_momentum`, `actual_tool_accelerometer`.
  - `safety_mode` is deprecated; use `safety_status`.
- **Version-gated fields:** each field lists the software version that introduced it. Check the table before relying on a field if the lab arm is on an older 5.x.
- **Official client:** UR's own Python client is https://github.com/UniversalRobots/RTDE_Python_Client_Library. ur_rtde wraps the same protocol.
- **From URScript:** `get_rtde_value("<name>")` reads any RTDE value in URScript, from 5.22.0 / 10.9.0.

---

## 9. Safety system (what will stop the arm)

**Stop categories** [UM §4.5 p.34]:
- **Cat 0:** power removed at once.
- **Cat 1:** controlled stop, then power removed.
- **Cat 2:** controlled stop with power kept (SS1/SS2).

**What triggers which** [UM §10.2.4 p.120]:
- E-stop → Cat 1.
- Safeguard stop and 3PE stop → Cat 2.
- **Limit violation → Cat 0.**
- Fault detection → Cat 0.

**Configurable safety functions and their tolerances** [UM §10.2.3 p.118–119] (same numbers as in the UR5e manual):

| Function | Tolerance | Function | Tolerance |
|---|---|---|---|
| Joint position limit | 5° | Force limit | 25 N |
| Joint speed limit | 1.15 °/s | Momentum limit | 3 kg·m/s |
| Safety planes | 40 mm | Power limit | 10 W |
| Tool orientation | 3° | Stopping time limit | 50 ms |
| Speed limit (TCP/elbow) | 50 mm/s | Stopping distance limit | 40 mm |
| Safe home | 1.7° | | |

- Speed and force limits apply at the tool flange, the elbow and the user-defined tool positions [UM p.118, p.130].
- Joint position limits, planes and orientation limits **account for expected stopping distance**: the robot slows *before* reaching them [UM p.118].
- **Normal / Reduced sets** [UM §10.2.5 p.121]:
  - Reduced limits for speed and momentum must be stricter than Normal [UM §10.3.4 p.127].
  - A trigger plane has a 20 mm band where both limit sets are allowed.
  - Switching by safety input can take **up to 500 ms**.
- **Recovery mode** [UM p.122, §10.3.4 p.127]:
  - Entered after a limit violation, or at power-on while outside the limits.
  - Fixed limits: joint speed 30 °/s, TCP speed 250 mm/s, force 100 N, momentum 10 kg·m/s, power 80 W (same as UR5e).
  - **Joint, plane and orientation limits are disabled** in Recovery, so move with care.
  - No programs can run; the arm is moved back by Freedrive or the Move tab.
- **Wrist clamping torque limit** [UM p.130–132]:
  - On by default; it limits the wrists' pushing torque.
  - It also sets a non-safety upper limit on base, shoulder and elbow torque windows.
  - Can be disabled from 5.25.
  - Relevant if fast paddle strokes run near joint torque limits.
- **Changing the safety configuration:**
  - Needs the safety password and an Apply-and-restart; the checksum then changes [UM §10.3–10.3.2 p.123–126].
  - **On the lab arm this belongs to the lab.** Never change it from code or without the owner.
- **Stopping time and distance data** for J0–J2, Cat 0/1/2, payload CoG at the flange: graphs in UM §14.2 p.190–198. Two sets: 33/66/100% of 10 kg (§14.2.1 p.190–193) and 33/66/100% of 12.5 kg (§14.2.2 p.194–198). Use the set that matches the lab arm's variant (§2).
- **Full safety function table:** UM §21 p.240+.
- **Hand-guided linear motion:** UM recommends a tool/elbow speed limit of at most 250 mm/s unless a risk assessment says otherwise [UM p.119]. That applies to hand-guiding, not autonomous bouncing, but the lab may have set it.

Protective-stop budget: see §6, the 50 stops per joint per type per 8 h limit (error 163).

---

## 10. Simulation for tuning (two layers)

### Layer 1: MuJoCo, for tuning the bounce controller (physics)

- **Model:** MuJoCo Menagerie `universal_robots_ur10e/ur10e.xml` + `scene.xml`, local copy in `third_party/mujoco_menagerie/universal_robots_ur10e/`. Needs MuJoCo ≥ 2.3.3. License BSD-3 [MJ].
- **Where it comes from:** derived from UR's public ROS1 `ur_e_description` URDF. Meshes were converted, collision geometry hand-made, and a home keyframe added. The README says the actuator, damping and armature values "have not been carefully tuned" [MJ README].
- **Actuators:** idealized **position servos** (`general`, affine bias) with `implicitfast` integration [MJ ur10e.xml].
  - All six joints: kp = 5000, bias damping 500 (`gainprm 5000`, `biasprm 0 -5000 -500`).
  - Force range: size-4 (base, shoulder) ±330 N·m, size-3 (elbow) ±150 N·m, size-2 (wrists) ±56 N·m. ROSD gives 54 N·m for the wrists (§3).
  - Joint damping 10 / 5 / 2 for size 4 / 3 / 2. Armature 0.1.
  - Joint range ±2π, elbow ±π (±3.1415).
- **Geometry vs UR's kinematics:** Menagerie's link offsets are rounded versions of the ROSD values (0.181, 0.613, 0.571, 0.174, 0.12 vs 0.1807, 0.6127, 0.57155, 0.17415, 0.11985 m).
- **Known discrepancy: flange position.** Menagerie puts `attachment_site` 0.100 m past the wrist-3 body. That is the UR5e's d6, not the UR10e's. UR's UR10e d6 is 0.11655 m (§4), so **the real flange is 16.6 mm further out** along the wrist-3 axis than Menagerie's site. The sim adds that offset itself; anything else that attaches to `attachment_site` must add it too.
- **Masses differ from ROSD:** Menagerie link masses are shoulder 7.778, upper arm 12.93, forearm 3.87, wrist 1 1.96, wrist 2 1.96, wrist 3 0.202 kg, vs ROSD 7.369, 13.051, 3.989, 2.1, 1.98, 0.615 (§4). The largest gap is wrist 3.
- **What MuJoCo is for:** ball–paddle contact, the ball's flight, restitution and spin effects, camera models, and closed-loop controller behaviour, all faster than real time.
- **What it does NOT reproduce:**
  - UR's servoJ filter (gain/lookahead lag).
  - The 2 ms command quantization and network latency.
  - Controller speed scaling.
  - Safety-limit stops.
  - Real joint flexibility, friction and backlash.
  - The real torque and current limits behind protective stops.
- **Make the sim honest:** model the command path explicitly. Route setpoints through a servoJ-like tracking filter plus a measured delay, at 500 Hz. Fit the filter to `target_q` → `actual_q` logs recorded from the real arm.

### Layer 2: URSim (Docker), for checking commands before they reach the controller

- **Image:** `universalrobots/ursim_e-series`. Tags 5.19–5.26 and `latest`; 5.26 is about 973 MB [URSIM].
  - `ROBOT_MODEL` options: UR3 UR5 UR7 UR8LONG UR10 UR12 UR15 UR16 UR18 UR20 UR30. Default UR5. In the e-Series image the names mean the e-Series arms, so **use `ROBOT_MODEL=UR10` for the UR10e**.
  - Which payload variant (10 kg or 12.5 kg) URSim's UR10 model reproduces is not stated in the sources read; check it in the simulator's About dialog or payload limits.
  - The URSim **Linux tarball needs a myUR login**; the Docker image does not.
- **Run it:**

  ```bash
  docker run --rm -it -e ROBOT_MODEL=UR10 \
    -p 5900:5900 -p 6080:6080 -p 29999:29999 -p 30001-30004:30001-30004 \
    -v "$HOME/ursim-programs:/ursim/programs" \
    universalrobots/ursim_e-series:5.26
  # GUI: http://localhost:6080/vnc.html?host=localhost&port=6080
  ```

  - Alternative from URTDE: a fixed-IP network, `docker network create --subnet=192.168.56.0/24 ursim_net`, then `--net ursim_net --ip 192.168.56.101`.
  - The External Control URCap reverse connection needs the robot to reach the PC, which is easier on a dedicated network.
- **URCaps:** copy the `.jar` into `/urcaps` through a derived image, or mount a folder of `.jar` files at `/urcaps` [URSIM].
- **Before connecting:** in the simulator, enable Remote Control and the needed Services, exactly as on the real arm (§6).
- **Pin the version:** **use the same tag as the lab arm's software version** (§2).
- **Host machine: the image is amd64-only.**
  - **Use the Windows laptop** for URSim and MuJoCo. It runs URSim natively through Docker Desktop with the WSL2 backend, provided the laptop has an x86-64 CPU (Intel/AMD). A Windows-on-ARM laptop (Snapdragon) would emulate, like a Mac.
  - On an M-series Mac the image runs under emulation, so it is slow and its *timing is not representative*. Use the Mac for editing only.
  - Docker Desktop publishes ports through WSL2's NAT, so `-p` mappings work, but they add a network hop. For latency measurements, compare against a real-arm log rather than trusting URSim timing.
  - The External Control URCap reverse connection (robot → PC) has to reach the Windows host through Docker's networking and Windows Firewall. Allow the `ur_cap_port` inbound.
- **What URSim validates:**
  - The real controller software accepts the script and command stream.
  - Remote/local mode and services behave as on the arm.
  - Joint limits, safety planes and configured speed, momentum and power limits apply, along with speed scaling.
  - Program flow and watchdog behaviour work.
  - Factory-preset safety values can be read off it.
- **What it can't validate:** ball physics, the real arm's dynamics, or protective stops caused by real motor and torque behaviour. *That URSim doesn't reproduce torque-based protective stops is an expectation from its simulated-robot design; confirm it.* Real-arm trials stay necessary, at low speed first.

**Suggested flow:**
1. Tune the controller in MuJoCo.
2. Replay the exact recorded 500 Hz setpoint stream against URSim at the same software version, checking that nothing triggers a stop, a fault or speed scaling.
3. Then run on the lab arm with the lab's safety config.

---

## 11. Arm-side facts for sensing integration

**Mounting chosen:** the cameras are world-fixed on one rigid stereo bar beside the arm (plan Key Decisions). Notes below about arm-mounted cameras, camera payload and camera cabling along the arm apply only if that decision changes.

- **Two clocks.**
  - RTDE `timestamp` is seconds since controller start [RTDE]. Camera frames are stamped by the PC or camera clock.
  - Fusing them needs an explicit offset estimate, e.g. RTDE packet receive time minus `timestamp`, filtered, with network jitter measured.
  - Without that, the paddle pose for a frame is wrong by the offset error times the paddle speed.
- **Pose at exposure time.** RTDE gives `actual_TCP_pose` and `actual_q` at 500 Hz, so interpolate to each frame's mid-exposure time.
  - This matters most if cameras are **mounted on the arm or paddle**: every ball estimate then depends on the arm pose at that instant.
  - The Hexa-Bouncer TODO notes the same synced-state requirement for its end-effector-mounted cameras.
  - World-fixed cameras avoid this dependency for ball tracking, though the paddle pose still comes from RTDE.
- **Latency components on the arm side:**
  - 2 ms controller cycle.
  - PC loop jitter, made worse without an RT kernel (§7.1).
  - Network.
  - **servoJ tracking lag**, set by gain and lookahead_time. Not published; measure it (§7.2).
  - Any speed scaling (§7.3).
  - Measure the full chain end to end: command issued → `actual_q` responds.
- **Hand-eye calibration.**
  - Repeatability is ±0.05 mm, but absolute accuracy is not published, and nominal DH differs from the calibrated kinematics (§4).
  - Calibrate cameras against TCP poses read from RTDE, using the controller's FK or the arm's calibration file rather than nominal DH.
  - Set the TCP to the paddle face (§5).
- **Payload budget for arm-mounted sensors.** Cameras, mount and cable all count toward payload mass, CoG and inertia (§5), and they reduce the arm's capacity to accelerate [UM §9.1 p.97]. The paddle should stay light.
- **Cabling.** The tool connector has no data lines (§5), so camera USB or Ethernet cables must run outside the arm.
- **Possible hardware trigger and sync signals.**
  - Controller digital outputs (16 DO, 24 V) and tool digital outputs (2 DO) can be set from URScript or RTDE.
  - One use is triggering cameras or marking events, such as a pulse at stroke start, to align clocks.
  - *Output switching latency and jitter are not stated in the sources read; measure before relying on them.*
- **Impact sensing.** `actual_tool_accelerometer` and the flange F/T sensor (range ±100 N; DS) can detect ball–paddle contact, as a timing cross-check for vision. A ping-pong ball's contact force is small compared with the UR10e F/T precision of ±5.0 N, *so the F/T sensor may not resolve it. Verify on the arm.*

---

## 12. Hard rules for agents writing code against this arm

1. **Never run code on the lab arm that hasn't run cleanly against URSim at the same software version** (§10).
2. **Never change the safety configuration, network/security settings, or installed URCaps on the lab arm from code**, and never suggest doing so as a fix. Those belong to the lab (§2, §9).
3. **Never assume UR default limits.** Read the lab values in §2; when a row is blank, ask.
4. **Always set a watchdog** (`setWatchdog`/`rtde_set_watchdog`) when streaming servoJ/speedJ, and always end with `servoStop()`/`speedStop()` in a `finally` block.
5. **Never feed raw vision output straight into servoJ targets.** Plan or filter them first (§7.2). Keep the 500 Hz loop free of vision work.
6. **Always set payload mass, CoG, inertia and TCP** for the actual paddle and mounts before fast motion (§5).
7. **Log every cycle:**
   - `timestamp`, `target_q`, `actual_q`, `actual_qd`, `actual_TCP_pose`.
   - `speed_scaling`, `target_speed_fraction`, `safety_status`, `robot_mode`, `runtime_state`.
   - These logs are how latency, scaling and stops get diagnosed.
8. **Use RTDE (30004) for anything timing-critical**, not primary, secondary or real-time (§6).
9. **Keep the working pose clear of** the inner cylinder above the base, full extension, wrist alignment, and the elbow beyond ±160° (§3, §4).
10. **Treat protective stops as a scarce budget on the real arm** (50 per joint per type per 8 h → error 163; §6). Tune aggressive behaviour in MuJoCo.
11. **Don't call one `RTDEControlInterface` from several threads** without a lock (§7.1).
12. **Joint order is `[base, shoulder, elbow, wrist1, wrist2, wrist3]`, poses use rotation vectors, units are SI.** Don't mix in degrees or Euler angles at interfaces (§4).
13. **Mounting:** M6 bolts no deeper than 8 mm into the flange (§5).

---

## 13. Open unknowns and conflicts (resolve on the lab arm, then update §2)

| Item | Status |
|---|---|
| Lab software version (PS5 vs PolyScope X) | Unknown. It decides ur_rtde Option 1 vs External Control URCap (§7.1) and which manual (UM/UMX, SD/SDX) applies. Get it from the lab owner before the lab weekend: the URSim rehearsal needs the matching version (plan R20) |
| UR10e payload variant: 10 kg (built before May 2021) or 12.5 kg | Unknown. Read the arm label or serial number (§2). It picks the payload curve (§5) and the stopping-data set (§9). The DOI's serial key lists "0 = UR10e" and "2 = UR10e (12kg payload)" [UM §20.1 p.231] |
| Factory and lab safety limit values | Not published; read from the pendant or URSim (§2) |
| Elbow range: ±160° (UM) vs ±180° (ROSD) vs ±360° (DS/UMX) | Conflict; using ±160° (§3) |
| Wrist torque: 54 N·m (ROSD) vs 56 N·m (Menagerie force range) | Conflict; using 54 N·m (§3, §10) |
| Menagerie `attachment_site` at 0.100 m vs UR10e d6 0.11655 m | Known; the sim adds the 16.6 mm itself (§10) |
| Menagerie link masses vs ROSD (wrist 3: 0.202 vs 0.615 kg) | Known; affects sim dynamics only. Not resolved (§10) |
| Safety function count: 21 (UM) vs 23 (DS) | Conflict; no effect on code |
| servoJ `lookahead_time` minimum: 0.01 s (SD) vs 0.03 s (URTDE) | Conflict; using ≥ 0.03 s (§7.2) |
| servoJ tracking lag vs gain/lookahead | Not published; measure (§7.2) |
| Digital output latency for camera triggering | Not in the sources read; measure (§11) |
| Whether URSim reproduces torque-based protective stops | Expected not; confirm (§10) |
| What ur_rtde's `FLAG_UPPER_RANGE_REGISTERS` does exactly | Inferred from its name; check the ur_rtde source (§7.1) |
| Absolute positioning accuracy | Not published; rely on the calibrated kinematics (§4, §11) |
| Windows sim laptop CPU (x86-64 vs ARM) | Unknown; URSim needs x86-64 to run natively (§10) |
| Lite 6 paddle attachment | Open; options and decisions so far in §14 |
| Lite 6 flange dimensions and bolt depth | Estimated from the Menagerie mesh; measure on the arm (§14.3) |

---

## 14. UFACTORY Lite 6: paddle attachment (open, revisit)

**Status (2026-12-16): open. Revisit before anything is made for the flange.** The lab time is about 48 hours, for
both testing and integrating the setup, so whatever is chosen has to be simple to make and bolt on. What follows is
what has been decided and ruled out so far, and the options still on the table. Sim numbers are 200 randomized drops
(`bouncer sweep dropset`, seed 0) at the Lite 6's datasheet limits (180°/s, 20 rad/s²) with the target shaper on.

### 14.1 Decided

- **The paddle needs an attachment. Bouncing the ball on the bare flange is ruled out** (user, 2026-12-16). The
  flange face isn't a usable surface: its centre, where the ball would be aimed, is a bore, and bolt holes sit around
  it (§14.3). In the sim, even a solid flat disc of the flange's size does poorly: 52/200 at 25 mm radius and 109/200
  at 35 mm, and those discs have no bore or holes.
- **The Robotiq Hand-E is ruled out.** It weighs 1.07 kg with its coupling (§5), and the Lite 6's payload is 600 g
  (docs.lite6.ufactory.cc, "Technical Specifications").
- **The Lite 6's own gripper is ruled out.** It can't hold the paddle's 24 mm handle (`docs/control-and-simulation.md`, "Lite 6").
- **Minimum for first tests:** a flat plate bolted to the flange's hole pattern, covering the bore and the holes.
  This is a simple plate, not a custom end effector. It can be larger than the flange.

### 14.2 Options still open

| Option | What it is | Sim result | Working point | Mass on the flange | Open issues |
|---|---|---|---|---|---|
| A. Handle clamp (the sim's default) | A printed plate and two jaws hold the paddle's handle, like the Hand-E but short | 155/200 (e_n 0.85) | face (0, 0.40, 0.25) m, handle at 45°; good margins | ~250 g, CoG ~0.12 m out | Must be designed and made; grip slip and handle flex not checked on the Lite 6 |
| B. Blade on the flange | Handle cut off; the wooden blade, rubber kept, fixed to a plate on the flange from the back (no bolts through the rubber), centred on the flange axis | 158/200 (e_n 0.85) | Only 2 of 70 face-up points tried have positive margins, both ~0.30 m out and 0.40–0.45 m high. At (0, 0.30, 0.45): reach margin 1.2–1.8 cm, wrist 2 only 10–12° past its 20° rule | ~130–180 g, CoG 1–2 cm out | Bounce zone ~0.2 m higher than option A, so check the camera volume; little room to move the arm relative to the table |
| C. Flat plate as the test surface | Option 14.1's plate, no rubber, used to bounce on directly | 160/200 at 50 mm radius, 182/200 at 75 mm (e_n 0.88, a guess for a hard face) | Same as B | Plate only | No rubber: restitution and spin differ from a paddle. Use a matte finish, so glare doesn't confuse the ball detector |
| D. Angled wedge | A wedge (e.g. 30–45°) between the flange and the blade, so the face points up without the wrist pointing up | Not simulated | Expected to allow lower points with more margin, closer to A's | Plate + blade | Needs a new sim mount before it's chosen |

- Bounce performance hardly depends on the mount: A and B score the same, and their failures are the same kind
  (walk-off driven by the command path's dead-time jitter). The choice is about reach, the camera volume, what
  can be made in time, and the payload.
- In joint acceleration per unit of paddle acceleration, B costs about the same as A (vertical 3.9 vs 3.5 rad/s²
  per m/s², sideways 3.3 vs 3.7, tilt 1.0 vs 1.4).
- The sim doesn't model arm dynamics, so B's and C's lighter payload and shorter lever aren't credited in these numbers.
- The sim counts any contact inside the face radius as a clean hit on a flat face; real edges, chamfers and holes
  are not modelled.
- Results: `results/20261216-022821-lite6-flange-mount-n200` (B), `…-023556-lite6-bare-flange-r25mm-en088-n200`,
  `…-023655-…-r35mm-…`, `…-023810-…-r50mm-…`, `…-023933-…-r75mm-…` (bare and plate discs, all `20261216-`).
  The working-point search (B) was a scratch script, not stored.

### 14.3 Lite 6 flange facts (to confirm on the arm)

| Fact | Value | Source |
|---|---|---|
| Flange standard | DIN ISO 9409-1-A50/63, M5×6 | docs.lite6.ufactory.cc, "Technical Specifications" |
| Outer diameter of the flat face | ~75.6 mm (estimate) | Menagerie `ufactory_lite6` link-6 mesh, measured 2026-12-16 |
| Centre bore | ~33 mm across, no flat surface inside it (estimate) | Same mesh |
| Holes | Features around 25 mm radius, consistent with a 50 mm bolt circle (estimate) | Same mesh |
| Flange face position in the sim | At the `link6` body origin (`flange_pos` 0) | `bouncer/scene.py` `ARMS["lite6"]` |
| Maximum bolt depth, dowel pin | Unknown | Read the Lite 6 Hardware Manual (V2.6.x, ufactory.cc) |

The mesh may be simplified. **Measure the flange with calipers and read the hardware manual's flange drawing
before making any plate.**

### 14.4 Before revisiting

1. Measure the flange (outer diameter, bore, hole pattern and thread depth) and fill in §14.3.
2. Simulate option D (wedge angles 30–45°) and compare its working points with A and B.
3. Check the camera bar's view and calibrated volume against each option's bounce zone (A ~0.25 m high, B/C ~0.45 m).
4. Measure the chosen face's restitution (the sim swept e_n 0.75–0.92).
5. Check the chosen pose against the table and the cell's keep-out boxes.
