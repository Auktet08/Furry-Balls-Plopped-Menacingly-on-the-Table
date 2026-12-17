"""Tessellate the cell CAD into meshes for MuJoCo: every placed part except the arm the CAD draws (a UR3e).

Needs OpenCascade's Python bindings (`pip install -e ".[cad]"`, i.e. cadquery-ocp), which the control venv does not
have; they are imported inside the functions, so `--help` works without them:

    <python with OCP> -m bouncer cell-meshes [STEP file]      (default: the cell CAD in workspace_bounds/)

Writes one binary STL per part to workspace_bounds/meshes/cell/ (generated, not in git) and a manifest.json listing
them; `bouncer cell-view` shows them. The meshes belong to the cell, not to one task. The vertices are written
where the CAD puts them; nothing is moved, scaled or replaced. The only changes are units and axes, to the cell frame of
workspace_bounds/bounds.yaml: metres, +z up (CAD +Y), +y from the riser toward the case (CAD +Z), +x = CAD -X. The
origin is the bottom centre of the arm base drawn on the robot plate (step_boxes.BASE): a point in the CAD, not a
claim about where the real Lite 6 stands.
"""

import argparse
import json
import re
import struct
import sys
from pathlib import Path

import numpy as np

from bouncer import paths

STEP = paths.CELL_CAD
OUT = paths.CELL_MESHES

BASE = (526.35, 1336.4, 1223.95)   # CAD mm; the same point as workspace_bounds/step_boxes.py
SKIP = ("0_1.STEP.SLDASM",)        # the UR3e and its mount assembly
LINEAR_DEFLECTION = 0.2            # mm, chord error of the tessellation
ANGULAR_DEFLECTION = 0.25          # rad


def category(name):
    if name.startswith("730-"):
        return "travel"
    if name.startswith("2975"):
        return "case"
    return "frame"


def to_cell(p):
    """CAD mm points (N, 3) -> cell-frame metres. A proper rotation, so triangle winding is kept."""
    p = np.asarray(p, float)
    return np.stack([-(p[:, 0] - BASE[0]), p[:, 2] - BASE[2], p[:, 1] - BASE[1]], axis=1) / 1000


def triangles(shape):
    """All triangles of a located shape, CAD mm, outward winding: (N, 3, 3)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, LINEAR_DEFLECTION, False, ANGULAR_DEFLECTION, True)
    tris = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            nodes = []
            for i in range(1, tri.NbNodes() + 1):
                q = tri.Node(i).Transformed(trsf)
                nodes.append((q.X(), q.Y(), q.Z()))
            nodes = np.array(nodes)
            idx = np.array([[tri.Triangle(i).Value(k) for k in (1, 2, 3)] for i in range(1, tri.NbTriangles() + 1)])
            if face.Orientation() == TopAbs_REVERSED:
                idx = idx[:, ::-1]
            tris.append(nodes[idx - 1])
        exp.Next()
    return np.concatenate(tris) if tris else np.zeros((0, 3, 3))


def write_stl(path, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"cell CAD part".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def tessellate(step=STEP):
    """Read the STEP, write the meshes and the manifest to OUT."""
    from OCP.OCP.collections import Sequence_TDF_Label
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(step)) != 1:
        sys.exit(f"cannot read {step}")
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else "?"

    parts, skipped = [], []

    def walk(label, loc):
        target = label
        if tool.IsReference_s(label):
            target = TDF_Label()
            tool.GetReferredShape_s(label, target)
            loc = loc.Multiplied(tool.GetLocation_s(label))
        if name(target) in SKIP:
            skipped.append(name(target))
            return
        if tool.IsAssembly_s(target):
            kids = Sequence_TDF_Label()
            tool.GetComponents_s(target, kids)
            for i in range(1, kids.Length() + 1):
                walk(kids.Value(i), loc)
        else:
            parts.append((name(target), tool.GetShape_s(target).Moved(loc)))

    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location())

    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("*.stl"):
        old.unlink()
    manifest = {"source": Path(step).name, "frame": "cell frame of workspace_bounds/bounds.yaml, metres",
                "origin_cad_mm": BASE, "skipped": skipped,
                "linear_deflection_mm": LINEAR_DEFLECTION, "angular_deflection_rad": ANGULAR_DEFLECTION, "parts": []}
    for i, (pname, shape) in enumerate(parts):
        tris = triangles(shape)
        if not len(tris):
            print(f"  {pname}: no triangles, left out")
            continue
        cell = to_cell(tris.reshape(-1, 3)).reshape(-1, 3, 3)
        fname = f"{i:02d}_{re.sub(r'[^A-Za-z0-9]+', '_', pname).strip('_')}.stl"
        write_stl(OUT / fname, cell)
        flat = cell.reshape(-1, 3)
        entry = {"name": pname, "category": category(pname), "file": fname, "triangles": len(cell),
                 "min": flat.min(0).round(4).tolist(), "max": flat.max(0).round(4).tolist()}
        manifest["parts"].append(entry)
        print(f"  {entry['category']:6s} {pname}: {len(cell)} triangles, box {entry['min']} .. {entry['max']}")
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=1))
    print(f"wrote {len(manifest['parts'])} parts to {OUT} (skipped {skipped})")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer cell-meshes", description=__doc__.splitlines()[0])
    ap.add_argument("step", nargs="?", default=str(STEP), help="the cell CAD (default: %(default)s)")
    args = ap.parse_args(argv)
    try:
        import OCP  # noqa: F401
    except ImportError:
        sys.exit("cell-meshes needs OpenCascade's Python bindings: pip install -e \".[cad]\" (cadquery-ocp)")
    tessellate(args.step)


if __name__ == "__main__":
    main()
