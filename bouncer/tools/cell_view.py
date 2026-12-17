"""The cell exactly as the CAD draws it, without an arm: frame, travel plate and brackets, and the Pelican iM2975 base.

Every shape is a mesh tessellated from "Finalized Design - Coordinated with Doug Ball (1).STEP" by
`bouncer cell-meshes` (bouncer/tools/cell_meshes.py) into workspace_bounds/meshes/cell/, at the place the CAD puts
it. Nothing is moved or approximated. The case is the one the CAD places, which is Pelican's
2975-base_internal_tub.stp (same volume, area and size as the file in workspace_bounds/).
Left out: the arm the CAD draws (a UR3e), and the lid, which the CAD does not place.

Frame: the cell frame of workspace_bounds/bounds.yaml, in metres. +z up, +y from the riser toward the case, +x to the
right as seen from behind the riser. The origin is the bottom centre of the arm base the CAD draws on the robot plate.
The floor plane is at the bottom of the levelling feet.

Geom groups (toggle them in the viewer's Group panel): 0 frame and floor, 1 travel plate and brackets, 2 case.

The CAD is not checked against the real cell yet (docs/measurements-to-verify.md); comparing the two is what this
viewer is for.

Run:  python -m bouncer cell-view                  (viewer)
      python -m bouncer cell-view --render out.png (offscreen; needs MUJOCO_GL=egl under WSL)
"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from bouncer import paths

MESHES = paths.CELL_MESHES

GROUPS = {"frame": 0, "travel": 1, "case": 2}
RGBA = {"frame": [0.72, 0.74, 0.78, 1], "travel": [0.45, 0.50, 0.58, 1], "case": [0.15, 0.15, 0.15, 0.55]}


def load_manifest():
    path = MESHES / "manifest.json"
    if not path.exists():
        raise SystemExit(f"{path} is missing: run `bouncer cell-meshes` with a python that has cadquery-ocp")
    return json.loads(path.read_text())


def build_spec():
    parts = load_manifest()["parts"]
    floor_z = min(p["min"][2] for p in parts if p["category"] == "frame")

    spec = mujoco.MjSpec()
    spec.meshdir = str(MESHES)
    spec.visual.global_.azimuth, spec.visual.global_.elevation = 60, -30   # from behind the riser, to its left
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 960
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.3, 0.5, 0.7], rgb2=[0, 0, 0], width=512, height=3072)
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     mark=mujoco.mjtMark.mjMARK_EDGE, rgb1=[0.2, 0.3, 0.4], rgb2=[0.1, 0.2, 0.3],
                     markrgb=[0.8, 0.8, 0.8], width=300, height=300)
    floor_mat = spec.add_material(name="floor", texuniform=True, texrepeat=[10, 10], reflectance=0.1)
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"

    world = spec.worldbody
    world.add_light(pos=[0, 0.2, 1.5], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, pos=[0, 0, floor_z], size=[0, 0, 0.05],
                   material="floor", group=0)
    for p in parts:
        name = Path(p["file"]).stem
        spec.add_mesh(name=name, file=p["file"], inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        world.add_geom(name=f"{p['category']}/{name}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name,
                       group=GROUPS[p["category"]], rgba=RGBA[p["category"]], contype=0, conaffinity=0)
    return spec


def render(path, width=960, height=720):
    import cv2
    m = build_spec().compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, height, width)
    views = [(60, -30, 1.9, [-0.13, 0.2, -0.2]),     # behind the riser, to its left
             (90, -89.9, 1.6, [-0.13, 0.2, -0.2]),   # top down, +y up the image
             (0, 0, 1.8, [-0.13, 0.2, -0.2]),        # side view from -x, looking along +x
             (90, -12, 1.4, [-0.13, 0.2, -0.25])]    # from behind the riser, low
    imgs = []
    for az, el, dist, look in views:
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance, cam.lookat[:] = az, el, dist, look
        r.update_scene(d, cam)
        imgs.append(r.render())
    grid = np.concatenate([np.concatenate(imgs[:2], axis=1), np.concatenate(imgs[2:], axis=1)], axis=0)
    cv2.imwrite(str(path), cv2.cvtColor(grid, cv2.COLOR_RGB2BGR))
    print(f"wrote {path}: {m.ngeom} geoms, {m.nmesh} meshes, {m.nmeshface} triangles")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer cell-view", description=__doc__.splitlines()[0])
    ap.add_argument("--render", metavar="PNG", help="render four views to a PNG instead of opening the viewer")
    args = ap.parse_args(argv)
    if args.render:
        return render(args.render)
    import mujoco.viewer
    m = build_spec().compile()
    mujoco.viewer.launch(m, mujoco.MjData(m))


if __name__ == "__main__":
    main()
