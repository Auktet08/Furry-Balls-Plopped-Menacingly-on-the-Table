# Request to the UR10e lab owner (draft, plan R20–R21)

Draft written 2026-12-14 for the user to edit and send. Nothing here has been sent. Questions come from
`ARM.md` §2 (lab values), §5 (gripper), §6–§7 (interfaces), and the plan's R20–R22. The answers go into
`ARM.md` §2 and unblock the URSim rehearsal (R18), which has to run at the lab arm's exact software version.

---

**Subject:** UR10e weekend: a few setup questions before I book it

Hi <name>,

I'm getting ready for the weekend on the UR10e (a ping-pong ball bouncing on a paddle held in the Hand-E gripper,
guided by two cameras on a stand next to the arm). I rehearse everything in simulation, and in UR's own simulator
(URSim) at your arm's software version, before anything runs on the arm. I won't change any safety, network or
URCap setting. Could you tell me the following? Screenshots of the PolyScope screens are fine.

**Software and access**
1. PolyScope version (PolyScope 5.x or PolyScope X 10.x) and the robot's serial number, from the About dialog.
   (The serial number tells me whether it's the 10 kg or the 12.5 kg payload version.)
2. Is the Remote Control feature enabled (Settings → System → Remote Control)? Am I allowed to switch the arm to
   Remote Control for the runs?
3. Which services are enabled (Settings → Security → Services: Primary, Secondary, Real-time, RTDE, Dashboard)?
   Is there an inbound subnet restriction or blocked ports?
4. Installed URCaps. If it's PolyScope X: is the External Control URCap installed? (If not, could you install
   it? I won't install anything myself.)
5. Are any fieldbus adapters in use (EtherNet/IP, PROFINET, MODBUS)? It decides which RTDE registers my
   control library may use.

**Safety settings** (I only need to read them, to rehearse with the same limits)
6. The safety checksum, and whether the arm runs a factory preset or custom limits.
7. The Normal and Reduced limits: power, momentum, stopping time and distance, **tool speed**, tool force,
   elbow speed and force. **The tool speed limit matters most**: the paddle needs about 0.25 m/s at each hit and
   up to about 1 m/s for short corrections. What triggers Reduced mode (a plane or an input)?
8. Joint limits, safety planes or tool-orientation limits, if any are set.

**Network**
9. The robot's IP and subnet, and how a laptop should connect (direct Ethernet cable or the lab network).
   The control library opens a connection from the robot back to the laptop (port 50002 by default): is that
   allowed?

**Gripper (Robotiq Hand-E)**
10. Which fingertips are fitted (the stock flat NBR pads or others)? A photo would help.
11. May I hold a standard ping-pong paddle by its handle with it?
12. How is it opened and closed from a program: is the Robotiq URCap installed, and which version?
13. Which grip force setting may I use?
14. **Is the gripper's emergency auto-release configured?** After an emergency stop it can open the fingers,
    which would drop the paddle. I'd like to know before I press the e-stop.
15. The payload and TCP already saved for the gripper. May I set my own payload and TCP for the paddle in my
    program (gripper + paddle about 1.24 kg)?

**The weekend**
16. Mounting of the arm (floor, table or wall, and its angle).
17. Room next to the arm for a camera stand about 1–1.5 m away, a dark backdrop and two lights, with mains
    power.
18. Who should I ask if something comes up during the weekend? Does someone need to be present?

Thanks!

---

## After the answers come back

- Fill `ARM.md` §2 and the plan's R20 entry.
- The version (question 1) picks the URSim image tag for R18. The tool speed limit (question 7) decides whether
  the sideways trims need a speed cap: in sim on the UR10e, a 250 mm/s limit would bite in 1995 of 2000 grid
  runs, for a median 3% of the time (plan R16).
- The serial number (question 1) gives the payload variant (`ARM.md` §2). The mounting (question 16) decides the
  working pose: in sim the UR10e's wrist sits only about 5.5 cm above the base's plane (plan R16).
- Fieldbus use (question 5) decides `FLAG_UPPER_RANGE_REGISTERS` in `ur_rtde` (`ARM.md` §7.1).
- The auto-release answer (question 14) goes into the weekend's stop procedure (plan R25).
