"""Turn the cell CAD (STEP) into keep-out boxes in the arm's base frame.

Needs OpenCascade's Python bindings: `pip install cadquery-ocp` (Python 3.12).

    python step_boxes.py "Finalized Design - Coordinated with Doug Ball (1).STEP"

Prints every placed part with its axis-aligned box, in metres, in the robot base
frame. The CAD is Y-up, in mm. The base frame is: origin at the centre of the
bottom of the arm base, +z up (CAD +Y), +y toward the tub (CAD +Z), and
+x = CAD -X, which makes the frame right-handed.
"""
import sys

from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.OCP.collections import Sequence_TDF_Label
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

# Bottom centre of the arm base drawn on the riser (ur3e_base in the CAD; the Lite 6 mounts there), CAD mm.
BASE = (526.35, 1336.4, 1223.95)


def to_base(lo, hi):
    """CAD mm box corners -> base-frame metre box (min, max)."""
    bx, by, bz = BASE
    xs = sorted([-(lo[0] - bx), -(hi[0] - bx)])
    ys = [lo[2] - bz, hi[2] - bz]
    zs = [lo[1] - by, hi[1] - by]
    mn = [round(v / 1000, 3) for v in (xs[0], ys[0], zs[0])]
    mx = [round(v / 1000, 3) for v in (xs[1], ys[1], zs[1])]
    return mn, mx


def main(path, max_depth=4):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(path)
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
        return "?"

    def walk(label, loc, depth):
        target = label
        if tool.IsReference_s(label):
            target = TDF_Label()
            tool.GetReferredShape_s(label, target)
            loc = loc.Multiplied(tool.GetLocation_s(label))
        box = Bnd_Box()
        BRepBndLib.Add_s(tool.GetShape_s(target).Moved(loc), box, False)
        lo, hi = box.CornerMin(), box.CornerMax()
        mn, mx = to_base((lo.X(), lo.Y(), lo.Z()), (hi.X(), hi.Y(), hi.Z()))
        print(f"{'  ' * depth}{name(target)}: min {mn} max {mx}")
        if depth < max_depth and tool.IsAssembly_s(target):
            kids = Sequence_TDF_Label()
            tool.GetComponents_s(target, kids)
            for i in range(1, kids.Length() + 1):
                walk(kids.Value(i), loc, depth + 1)

    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), 0)


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 4)
