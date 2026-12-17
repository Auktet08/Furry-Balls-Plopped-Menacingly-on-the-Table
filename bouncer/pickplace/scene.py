"""Pick-and-place sim: a UFACTORY Lite 6 with the UFACTORY xArm Gripper picks a Red Bull can out of a Pelican case.

Kept minimal on purpose; measurements and boundaries get added as they come in. Values marked PLACEHOLDER are guesses.

The cell (workspace_bounds/): the arm stands on a riser plate in a Vention frame of 45 mm extrusions. The frame
surrounds an open Pelican iM2975 case; the lid is hinged on the case's far long side and opened 110 deg. Inside the
case lies the travel-system plate, hung from the frame's top rails by five Z brackets; its underside touches the case
floor. Seen from behind the arm, facing the case, the case is used in thirds, left to right: the can stands on the plate
in the left third, the middle third is empty, and a temporary boundary plane covers the right third.

Frames. World = the Lite 6's own base frame, as the xArm SDK reports poses: origin at the bottom centre of the base,
+x away from the base's cable connector (the cable faces away from the case, so +x points into the case), +z up,
+y to the left. The cell geometry is written in the cell frame of workspace_bounds/bounds.yaml (+y from the riser
into the case, +x to the right, same origin) inside a `cell` body turned -90 deg about z, so the CAD numbers stay as
the CAD gives them: world (x, y) = cell (y, -x).
UNVERIFIED: this mounting (base +x into the case) has not been checked on the real arm, and the bounce side
(bounds.yaml, ControlConfig.face_nominal, tools/lite6_check.py) assumes base +y into the case instead. Every
dimension below is from the CAD or a datasheet until measured: docs/measurements-to-verify.md.

Sources: frame, plate and brackets from the cell CAD ("Finalized Design - Coordinated with Doug Ball (1).STEP", read
with workspace_bounds/step_boxes.py); the case from Pelican's shells (2975-base_internal_tub.stp,
2975-lid_internal_tub.stp: the case without handles, latches or wheels). The CAD has the plate 16.5 mm above the
case floor; the case is raised here so the two touch, as they do in the cell.

Models (MuJoCo Menagerie): the arm is `ufactory_lite6/lite6.xml`; the gripper is `ufactory_xarm7/hand.xml` (the
xArm Gripper as Menagerie models it for the xArm 7), attached at the Lite 6 flange. The `gripper` actuator runs
0 (open) to 255 (closed). The `tcp` site is 172 mm out from the flange, UFACTORY's TCP offset for this gripper.

Payload: the xArm Gripper weighs ~800 g (0.75 kg in this model) and the can ~0.38 kg. The Lite 6 is rated for
600 g, so the real arm would be carrying about twice its rating. The sim does not enforce payload.

Run:  python -m bouncer pick-scene            (viewer; arm and gripper sliders in the Control panel)
      python -m bouncer pick-scene --check    (headless: builds, works the gripper, prints a few facts)
"""

import argparse
import math

import mujoco
import numpy as np

from bouncer.paths import MENAGERIE

CELL_QUAT = [math.cos(-math.pi / 4), 0, 0, math.sin(-math.pi / 4)]   # cell frame -> world (Lite 6) frame


def cell_to_world(x, y, z):
    return np.array([y, -x, z])


# ---- The cell, in cell-frame metres -----------------------------------------------------------------------------

FLOOR_Z = -0.395   # the floor under the frame's levelling feet

# The Vention frame as CAD boxes (min, max corners): robot plate and riser, front and side rails, corner posts,
# bottom rails and levelling feet. Corner brackets, gussets and end caps are left out.
FRAME = [
    ("robot_plate",        (-0.090, -0.090, -0.021), (0.090, 0.090, 0.007)),
    ("riser_arm_-x",       (-0.090, -0.090, -0.066), (-0.045, 0.045, -0.021)),
    ("riser_arm_+x",       (0.045, -0.090, -0.066), (0.090, 0.045, -0.021)),
    ("riser_back_rail",    (-0.045, -0.135, -0.066), (0.045, -0.090, -0.021)),
    ("riser_post_-x",      (-0.090, -0.135, -0.291), (-0.045, -0.090, -0.066)),
    ("riser_post_+x",      (0.045, -0.135, -0.291), (0.090, -0.090, -0.066)),
    ("riser_bottom_rail",  (-0.090, -0.135, -0.336), (0.090, -0.090, -0.291)),
    ("front_rail",         (-0.540, 0.045, -0.066), (0.270, 0.090, -0.021)),
    ("side_rail_+x",       (0.270, 0.090, -0.066), (0.315, 0.450, -0.021)),
    ("side_rail_-x",       (-0.585, 0.090, -0.066), (-0.540, 0.450, -0.021)),
    ("post_front_+x",      (0.270, 0.045, -0.291), (0.315, 0.090, -0.066)),
    ("post_front_-x",      (-0.585, 0.045, -0.291), (-0.540, 0.090, -0.066)),
    ("post_back_+x",       (0.270, 0.405, -0.291), (0.315, 0.450, -0.066)),
    ("post_back_-x",       (-0.585, 0.405, -0.291), (-0.540, 0.450, -0.066)),
    ("bottom_rail_+x",     (0.270, 0.045, -0.336), (0.315, 0.450, -0.291)),
    ("bottom_rail_-x",     (-0.585, 0.045, -0.336), (-0.540, 0.450, -0.291)),
    ("foot_riser_-x",      (-0.088, -0.133, FLOOR_Z), (-0.047, -0.092, -0.323)),
    ("foot_riser_+x",      (0.047, -0.133, FLOOR_Z), (0.088, -0.092, -0.323)),
    ("foot_front_+x",      (0.272, 0.047, FLOOR_Z), (0.313, 0.088, -0.323)),
    ("foot_front_-x",      (-0.583, 0.047, FLOOR_Z), (-0.542, 0.088, -0.323)),
    ("foot_back_+x",       (0.272, 0.407, FLOOR_Z), (0.313, 0.448, -0.323)),
    ("foot_back_-x",       (-0.583, 0.407, FLOOR_Z), (-0.542, 0.448, -0.323)),
]

# Travel system: a 10 mm plate hung from the top rails by five Z brackets of 15 mm bar (foot bolted on the plate,
# bar down the case, flange on the rail). Three brackets hang from the front rail, two from the side rails.
PLATE = ((-0.403, 0.120, -0.372), (0.132, 0.450, -0.362))
TRAVEL = [("travel_plate", *PLATE)]
for _i, (_x0, _x1) in enumerate([(0.094, 0.132), (-0.154, -0.116), (-0.403, -0.364)]):
    TRAVEL += [(f"bracket_front{_i}_foot", (_x0, 0.100, -0.362), (_x1, 0.151, -0.347)),
               (f"bracket_front{_i}_bar", (_x0, 0.100, -0.347), (_x1, 0.115, -0.021)),
               (f"bracket_front{_i}_flange", (_x0, 0.046, -0.021), (_x1, 0.115, -0.006))]
TRAVEL += [("bracket_back+x_foot", (0.094, 0.431, -0.362), (0.226, 0.450, -0.347)),
           ("bracket_back+x_bar", (0.211, 0.431, -0.347), (0.226, 0.450, -0.021)),
           ("bracket_back+x_flange", (0.211, 0.431, -0.021), (0.314, 0.450, -0.006)),
           ("bracket_back-x_foot", (-0.496, 0.431, -0.362), (-0.364, 0.450, -0.347)),
           ("bracket_back-x_bar", (-0.496, 0.431, -0.347), (-0.481, 0.450, -0.021)),
           ("bracket_back-x_flange", (-0.584, 0.431, -0.021), (-0.481, 0.450, -0.006))]

# Pelican iM2975. The inside narrows toward the floor (about 2 deg of draft); Pelican lists the inside as
# 29.0 x 18.0 in with an 11.8 in deep base and a 2.0 in deep lid, which the shells match at the rim.
CASE = {"centre_xy": (-0.135, 0.322),       # in the frame, from the cell CAD
        "outer": (0.762, 0.488), "height": 0.308, "floor": 0.0065,
        "inner_rim": (0.736, 0.456), "inner_floor": (0.714, 0.436), "wall": 0.012,
        "lid_depth": 0.054, "lid_open_deg": 110}
CASE_FLOOR_Z = PLATE[0][2]                  # inside floor = underside of the travel plate
CASE_RIM_Z = CASE_FLOOR_Z - CASE["floor"] + CASE["height"]

# The case in thirds, left to right from behind the arm (cell -x to +x): can | empty | boundary.
THIRD = CASE["inner_rim"][0] / 3
LEFT_THIRD_X = CASE["centre_xy"][0] - CASE["inner_rim"][0] / 2 + THIRD   # left | middle
RIGHT_THIRD_X = LEFT_THIRD_X + THIRD                                      # middle | right
BOUNDARY = True   # temporary: a plane over the right third at the rim, which the arm must not cross

# Red Bull 12 fl oz (355 ml) "sleek" can: ~58 mm diameter, ~156 mm tall (third-party figures; measure one).
# ~0.38 kg full: 355 ml at ~1.04 g/ml plus ~13 g of aluminium. It stands on the plate, in the left third.
# Reach (IK sweep, 2026-12-17, pads centred 110 mm up the can, boundary in place): only the corner of the left third
# nearest the arm works, can centre about cell x -0.29..-0.33, y 0.21..0.27, with the gripper upright or tilted up
# to 30 deg toward the arm, leaning over the empty middle third. No grasp is reachable 0.45 m or more from the base
# axis.
CAN = {"r": 0.029, "h": 0.156, "mass": 0.38,
       "cell_xy": (-0.303, 0.220)}          # 10 cm in from the plate's left and near edges (PLACEHOLDER)
PLACE_CELL_XY = (-0.18, 0.24)               # where it goes: the middle third, for the demo (PLACEHOLDER)

TCP_OFFSET = 0.172   # m along the tool axis from the flange

FRAME_RGBA = [0.72, 0.74, 0.78, 1]
TRAVEL_RGBA = [0.55, 0.58, 0.62, 1]
CASE_RGBA = [0.12, 0.12, 0.12, 0.45]        # see-through, so the can shows
BOUNDARY_RGBA = [0.9, 0.2, 0.1, 0.4]


def _box(body, name, lo, hi, rgba):
    lo, hi = np.array(lo), np.array(hi)
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=(lo + hi) / 2, size=(hi - lo) / 2, rgba=rgba)


def _add_case(cell):
    """The case base as a floor and four drafted walls (boxes whose inner faces follow the inside), and the lid."""
    cx, cy = CASE["centre_xy"]
    bottom = CASE_FLOOR_Z - CASE["floor"]
    _box(cell, "case_floor", (cx - CASE["outer"][0] / 2, cy - CASE["outer"][1] / 2, bottom),
         (cx + CASE["outer"][0] / 2, cy + CASE["outer"][1] / 2, CASE_FLOOR_Z), CASE_RGBA)
    depth, t = CASE_RIM_Z - CASE_FLOOR_Z, CASE["wall"]
    for axis in (0, 1):                     # walls facing x, then walls facing y
        rim, low = CASE["inner_rim"][axis] / 2, CASE["inner_floor"][axis] / 2
        tilt = math.atan2(rim - low, depth)                 # leans outward going up
        half_len = CASE["inner_rim"][1 - axis] / 2 + t      # along the wall, overlapping the corners
        for sign in (1, -1):
            inner_mid = (rim + low) / 2                     # inner face at mid-depth
            pos = [cx, cy, (CASE_FLOOR_Z + CASE_RIM_Z) / 2]
            pos[axis] += sign * (inner_mid + t / 2 * math.cos(tilt))
            size = [0, 0, math.hypot(depth, rim - low) / 2]
            size[axis], size[1 - axis] = t / 2, half_len
            rot_axis = [0, 0, 0]
            rot_axis[1 - axis] = 1 if axis == 0 else -1     # turns the top of the wall outward
            quat = np.zeros(4)
            mujoco.mju_axisAngle2Quat(quat, rot_axis, sign * tilt)
            cell.add_geom(name=f"case_wall_{'+' if sign > 0 else '-'}{'xy'[axis]}", type=mujoco.mjtGeom.mjGEOM_BOX,
                          pos=pos, quat=quat, size=size, rgba=CASE_RGBA)

    # Lid: hinged along the far rim (away from the arm), turned up and back by lid_open_deg. Drawn solid.
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, [1, 0, 0], -math.radians(CASE["lid_open_deg"]))
    lid = cell.add_body(name="lid", pos=[cx, cy + CASE["outer"][1] / 2, CASE_RIM_Z], quat=quat)
    lid.add_geom(name="lid", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, -CASE["outer"][1] / 2, CASE["lid_depth"] / 2],
                 size=[CASE["outer"][0] / 2, CASE["outer"][1] / 2, CASE["lid_depth"] / 2], rgba=CASE_RGBA)

    if BOUNDARY:
        _box(cell, "boundary", (RIGHT_THIRD_X, cy - CASE["inner_rim"][1] / 2, CASE_RIM_Z - 0.004),
             (cx + CASE["inner_rim"][0] / 2, cy + CASE["inner_rim"][1] / 2, CASE_RIM_Z), BOUNDARY_RGBA)


def build_spec():
    """The scene as an MjSpec, so later steps can add to it before compiling."""
    spec = mujoco.MjSpec.from_file(str(MENAGERIE / "ufactory_lite6/lite6.xml"))
    hand = mujoco.MjSpec.from_file(str(MENAGERIE / "ufactory_xarm7/hand.xml"))
    hand.body("xarm_gripper_base_link").add_site(name="tcp", pos=[0, 0, TCP_OFFSET])
    spec.attach(hand, prefix="gripper/", site=spec.site("attachment_site"))
    for i, act in enumerate(spec.actuators[:6]):   # Menagerie leaves the arm's unnamed; name them for the sliders
        act.name = f"joint{i + 1}"
    spec.actuator("gripper/fingers_actuator").name = "gripper"

    # Elliptic friction cones and a high impratio stop a gripped object creeping out of the pads under MuJoCo's soft
    # contacts (the settings Menagerie's own grasping scenes use).
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    spec.visual.global_.azimuth, spec.visual.global_.elevation = -30, -30   # from behind the arm, to its left
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.3, 0.5, 0.7], rgb2=[0, 0, 0], width=512, height=3072)
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     mark=mujoco.mjtMark.mjMARK_EDGE, rgb1=[0.2, 0.3, 0.4], rgb2=[0.1, 0.2, 0.3],
                     markrgb=[0.8, 0.8, 0.8], width=300, height=300)
    floor_mat = spec.add_material(name="floor", texuniform=True, texrepeat=[10, 10], reflectance=0.1)
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"

    world = spec.worldbody
    world.add_light(pos=[0, 0, 1.5], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, pos=[0, 0, FLOOR_Z], size=[0, 0, 0.05],
                   material="floor")
    cell = world.add_body(name="cell", quat=CELL_QUAT)
    for name, lo, hi in FRAME:
        _box(cell, name, lo, hi, FRAME_RGBA)
    for name, lo, hi in TRAVEL:
        _box(cell, name, lo, hi, TRAVEL_RGBA)
    _add_case(cell)
    cell.add_site(name="place", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[*PLACE_CELL_XY, PLATE[1][2] + 0.001],
                  size=[CAN["r"] + 0.01, 0.001, 0], rgba=[0.2, 0.8, 0.2, 0.5])

    can = world.add_body(name="can", pos=cell_to_world(*CAN["cell_xy"], PLATE[1][2] + CAN["h"] / 2))
    can.add_freejoint(name="can")
    can.add_geom(name="can", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[CAN["r"], CAN["h"] / 2, 0],
                 mass=CAN["mass"], rgba=[0.25, 0.35, 0.75, 1])

    # Menagerie's "home" keyframe faces +x, into the case; it covers the arm only, so the gripper (open) and the can
    # take their defaults.
    return spec


def build():
    return build_spec().compile()


def pad_gap(m, d):
    """Clear distance between the finger pads, m."""
    left, right = d.geom("gripper/left_finger_pad_1").xpos, d.geom("gripper/right_finger_pad_1").xpos
    return np.linalg.norm(left - right) - 2 * m.geom("gripper/left_finger_pad_1").size[1]


def check():
    m = build()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    gripper_mass = sum(m.body_mass[i] for i in range(m.nbody) if m.body(i).name.startswith("gripper/"))
    print(f"bodies {m.nbody}, geoms {m.ngeom}, nq {m.nq}, actuators {[m.actuator(i).name for i in range(m.nu)]}")
    print(f"mass: gripper {gripper_mass:.2f} kg + can {CAN['mass']:.2f} kg = {gripper_mass + CAN['mass']:.2f} kg"
          f" (Lite 6 rated payload 0.60 kg)")
    for label, ctrl in [("open", 0), ("closed", 255)]:
        d.ctrl[m.actuator("gripper").id] = ctrl
        mujoco.mj_step(m, d, nstep=int(1.5 / m.opt.timestep))
        print(f"gripper {label:6s} (ctrl {ctrl:3d}): pad gap {pad_gap(m, d) * 1000:5.1f} mm"
              f"  (can {CAN['r'] * 2000:.0f} mm)")
    print(f"tcp at home {np.round(d.site('gripper/tcp').xpos, 3)} m (world); case rim z {CASE_RIM_Z:.4f},"
          f" case floor z {CASE_FLOOR_Z:.3f}, plate top z {PLATE[1][2]:.3f};"
          f" thirds split at cell x {LEFT_THIRD_X:.4f}, {RIGHT_THIRD_X:.4f}")
    start = cell_to_world(*CAN["cell_xy"], PLATE[1][2] + CAN["h"] / 2)
    print(f"can after 3 s: centre {np.round(d.body('can').xpos, 4)} m world (started {np.round(start, 4)},"
          f" cell xy {CAN['cell_xy']})")
    arm = {m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith(("link", "gripper/"))}
    hits = {tuple(sorted((m.geom(c.geom1).name or m.body(m.geom_bodyid[c.geom1]).name,
                          m.geom(c.geom2).name or m.body(m.geom_bodyid[c.geom2]).name)))
            for c in d.contact[:d.ncon]
            if (m.body(m.geom_bodyid[c.geom1]).name in arm) != (m.body(m.geom_bodyid[c.geom2]).name in arm)}
    print(f"arm touching the cell at home: {sorted(hits) or 'nothing'}")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer pick-scene", description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="headless check instead of the viewer")
    if ap.parse_args(argv).check:
        return check()
    import mujoco.viewer
    m = build()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
