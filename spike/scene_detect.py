"""Find the objects on the table with both calibrated cameras and send the scene to path_check.py.

    .venv/bin/python spike/scene_detect.py --calib calib/<session>              # robot on the left (default)
    .venv/bin/python spike/scene_detect.py --calib calib/<session> --sam sam2_s.pt   # the larger SAM 2 model
    .venv/bin/python spike/path_check.py --listen                               # in another tab: checks each scene

Needs a calibration session with calibration.toml and world_frame.npz (desk_frame.py): the desk frame is Z up with
its origin at the centre of the iPad as it lay for the floor pair (z = 0 is the iPad's screen, ~1 cm above the
table: --table-z). Needs ultralytics and models/sam2_t.pt (or --sam).

Sending a scene (s): both frames are frozen and shown side by side. Click the CAN first, in camA (left) and in camB
(right); then n and the next object, and so on (left click = this object, right click = not this, u undo, SPACE send,
ESC cancel). Each click runs SAM 2 (Ravi et al. 2024) with the clicks as prompts, which gives one mask per object
per camera: no shadows, no holes, and an object half hidden behind another is still its own mask.
Then, for each object on its own:
    1. Its occupancy grid from ITS two masks only (1 cm cells, occupied where both masks agree; a column counts from
       the table up, with gaps of up to GAP_CELLS bridged). The grid's centre is the object's position, and its
       90th-percentile column the height.
    2. Its width in each camera: the mask's median row width at the object's distance. The footprint sent is a square
       of side max(width A, width B), centred on the position.
    3. Stacking: an object's columns may start above the table (a can standing on a book), and only its base columns
       count (object_geometry). An obstacle whose centre is over a lower obstacle's footprint rests on it: its box
       goes from that obstacle's top to its own top (rest_on_supports). Click each stacked object separately.
Why per object: with two cameras on one side, a grid built from all masks together stretches every footprint along
the sight lines (an 8 cm can read 10 x 15-17 cm with perfect masks) and merges objects that stand one behind the
other, so the gaps between objects came out wrong. Widths don't stretch, and the centres were within 1-1.5 cm in
offline tests. An object that one camera barely sees gets its width from the other camera, and its centre can be
off by up to its radius (1.9 cm in the 2026-12-14 test).

The path (path_check.py): pick the can, lift it, carry it MOVE_DIST sideways along robot +y, which is parallel to the
camera bar, away from the robot. Objects beside the can as both cameras see it are in its way. The map panel shows
the robot, its reach (0.25-0.80 m from the base axis), the grid's area and that move (red band).

The live view (no clicks needed): the background-difference masks and the shared grid, as before, only as a preview
of where things are. Keys: b background (table empty), n clear it, f hole fill and gap bridging off/on, s click the
objects and send, q quit. Trackbars: cutoff (brightness difference that counts) and min height (cm), preview only.
Every s writes runs/<time>-scene/: scene.json (if sent), detect.json (settings, the clicks, each object's position,
widths and height, why not sent), clicks.png (the click window with the masks), obj<k>_cam?.png (each object's SAM
masks; obj0 = the can), view.png, cam?.png (frames), cam?_bg.png, cam?_mask_raw.png, cam?_mask.png, heights.npy and
heights.png (the preview's masks and grid).
"""

import argparse
import json
import socket
import time
import tomllib
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
TABLE_Z = -0.01      # m: tabletop in the desk frame; the desk frame's z = 0 is the iPad screen, ~1 cm above the table
GRID = (-0.60, 0.60, -0.45, 0.65)  # desk x min, x max, y min, y max of the occupancy grid, m
CELL = 0.01          # m
GRID_TOP = 0.40      # m above the table
MIN_H = 0.05         # m: shorter columns are ignored (shadows, noise)
MIN_CELLS = 6        # smallest footprint that counts as an object, cells
GAP_CELLS = 2        # a column's gaps of up to this many empty cells are bridged (with f on)
MASK_GROW = 3        # px: masks are grown this much to absorb calibration error (keeps the hull conservative)
REACH = (0.25, 0.80)  # sim_pick.REACH, m from the robot's base axis
ON_TABLE = 0.02      # m: an object whose own cells start lower than this stands on the table
BASE_BAND = 0.02     # m: an object's base columns start within this of its lowest (see object_geometry)
MOVE_DIST = 0.25     # path_check.MOVE_DIST: after the lift the can is carried this far along robot +y
MODELS = ROOT / "models"
OBJ_COLOURS = [(0, 140, 255), (0, 200, 0), (255, 0, 255), (255, 200, 0), (0, 255, 255), (255, 80, 80)]  # 0 = can
_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


# ---- geometry (importable, no cameras) ----
class CalibCam:
    """One calibrated camera, in the desk frame (m)."""

    def __init__(self, entry, R_desk, t_desk):
        self.name = entry["name"]
        self.size = tuple(entry["size"])                          # (width, height) px
        self.K = np.array(entry["matrix"], float)
        self.dist = np.array(entry["distortions"], float)
        self.rvec = np.array(entry["rotation"], float)
        self.tvec = np.array(entry["translation"], float)       # mm, world (camA) -> camera
        Rw = cv2.Rodrigues(self.rvec)[0]
        self.R_cd = R_desk @ Rw.T                                 # camera axes -> desk axes
        self.C = R_desk @ (-Rw.T @ self.tvec / 1000.0) + t_desk   # camera centre, desk frame, m
        self.fx = self.K[0, 0]

    def project(self, P):
        """Desk points (N, 3) -> pixels (N, 2) and in-front flags (N,)."""
        pc = (np.asarray(P, float) - self.C) @ self.R_cd           # camera coordinates, m
        uv = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.dist)[0].reshape(-1, 2)
        return uv, pc[:, 2] > 0.05


def load_calib(session):
    session = Path(session)
    cal = tomllib.loads((session / "calibration.toml").read_text())
    W = np.load(session / "world_frame.npz")
    cams = [CalibCam(cal[k], W["R"], W["t"]) for k in sorted(k for k in cal if k.startswith("cam_"))]
    assert [c.name for c in cams] == ["camA", "camB"], [c.name for c in cams]
    return cams


def bridge_gaps(occ, gap):
    """occ (nx, ny, nz) bool, z up -> the same with each column's runs of up to `gap` empty cells filled, where
    there is an occupied cell within `gap` cells below AND above. Nothing is added below a column's lowest occupied
    cell or above its highest. The table does NOT count as occupied: with two cameras, a ghost (where one camera's
    view of one object crosses the other's view of another) often starts 2-3 cm above the table, and bridging from
    the table would turn it into a standing object (offline test, 2026-12-14)."""
    if gap <= 0:
        return occ
    below, above = occ.copy(), occ.copy()
    for k in range(1, gap + 1):
        below[..., k:] |= occ[..., :-k]
        above[..., :-k] |= occ[..., k:]
    return below & above


def fill_holes(mask):
    """Fill everything inside each blob's outer outline."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = np.zeros_like(mask)
    cv2.drawContours(out, contours, -1, 255, thickness=-1)
    return out


class OccupancyGrid:
    """Cells above the table; occupied where both cameras' foreground masks agree."""

    def __init__(self, cams, grid=GRID, cell=CELL, top=GRID_TOP, table_z=TABLE_Z):
        self.cell = cell
        self.xs = np.arange(grid[0] + cell / 2, grid[1], cell)
        self.ys = np.arange(grid[2] + cell / 2, grid[3], cell)
        self.zs = np.arange(table_z + cell / 2, table_z + top, cell)
        X, Y, Z = np.meshgrid(self.xs, self.ys, self.zs, indexing="ij")
        self.shape = X.shape
        P = np.stack([X, Y, Z], -1).reshape(-1, 3)
        self.flat = []  # per camera: index into the flattened mask, or -1 where the cell is out of view
        for c in cams:
            uv, front = c.project(P)
            u, v = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
            ok = front & (u >= 0) & (u < c.size[0]) & (v >= 0) & (v < c.size[1])
            self.flat.append(np.where(ok, v * c.size[0] + u, -1))
        self.seen = ((self.flat[0] >= 0) & (self.flat[1] >= 0)).reshape(self.shape)[:, :, 0]  # floor cells both see

    def occupancy(self, masks, gap=GAP_CELLS):
        """Foreground masks (camA, camB) -> occupied cells (nx, ny, nz), gaps of up to `gap` cells bridged."""
        occ = np.ones(self.flat[0].shape, bool)
        for flat, m in zip(self.flat, masks):
            fg = m.ravel() > 0
            occ &= (flat >= 0) & fg[np.maximum(flat, 0)]
        return bridge_gaps(occ.reshape(self.shape), gap)

    def heights(self, masks, gap=GAP_CELLS):
        """Foreground masks (camA, camB) -> column heights (nx, ny), m, counted from the table up without a gap
        (after bridging gaps of up to `gap` cells). Used for the shared preview grid, where floating cells are
        ghosts."""
        return np.cumprod(self.occupancy(masks, gap), axis=2).sum(axis=2) * self.cell

    def spans(self, masks, gap=GAP_CELLS):
        """One object's masks -> per column (bottom, top), m above the table: the run of occupied cells that starts
        at the column's LOWEST occupied cell, not necessarily at the table. For per-object masks only: an object
        standing on another (a can on a book) starts above the table, and one object's own masks make no ghosts."""
        occ = self.occupancy(masks, gap)
        has = occ.any(axis=2)
        first = np.where(has, occ.argmax(axis=2), 0)
        below = np.arange(occ.shape[2]) < first[..., None]          # fill under the first cell, then run up
        top = np.cumprod(occ | below, axis=2).sum(axis=2)
        return np.where(has, first, 0) * self.cell, np.where(has, top, 0) * self.cell

    def objects(self, H, min_h=MIN_H, min_cells=MIN_CELLS):
        """Height map -> [{"xy": centre, "cells": (n, 2) desk xy, "height": m}], biggest first."""
        n, lab = cv2.connectedComponents((H >= min_h).astype(np.uint8), connectivity=8)
        out = []
        for k in range(1, n):
            ij = np.argwhere(lab == k)
            if len(ij) < min_cells:
                continue
            cells = np.c_[self.xs[ij[:, 0]], self.ys[ij[:, 1]]]
            out.append({"xy": cells.mean(0), "cells": cells, "height": float(np.percentile(H[lab == k], 90))})
        return sorted(out, key=lambda o: -len(o["cells"]))


class RobotFrame:
    """Virtual robot base beside the scene. Robot frame: origin at the base, +y towards the desk origin, z up."""

    def __init__(self, cams, side="left", dist=0.5):
        mid = (cams[0].C[:2] + cams[1].C[:2]) / 2
        view = -mid / np.linalg.norm(mid)                 # from the cameras towards the iPad centre
        left = np.array([-view[1], view[0]])              # left of the view direction, seen from behind the cameras
        side_u = left if side == "left" else -left
        self.base = side_u * dist
        self.y = -side_u
        self.x = np.array([self.y[1], -self.y[0]])

    def to_robot(self, p_xy):
        d = np.asarray(p_xy) - self.base
        return np.c_[d @ self.x, d @ self.y] if d.ndim == 2 else np.array([d @ self.x, d @ self.y])

    def as_dict(self):
        return {"base_desk": self.base.tolist(), "x_axis_desk": self.x.tolist(), "y_axis_desk": self.y.tolist()}


def row_width_px(mask):
    """Median width of a mask's rows, px (robust to a tapered top or a ragged bottom)."""
    m = mask > 0
    rows = np.flatnonzero(m.any(1))
    if not len(rows):
        return 0.0
    return float(np.median([np.ptp(np.flatnonzero(m[r])) + 1 for r in rows]))


def object_geometry(cams, grid, masks, table_z=TABLE_Z, gap=GAP_CELLS):
    """One object's masks (camA, camB) -> {xy (desk), bottom, height (= top), widths (per camera), size, cells}, or
    None when the two masks don't meet in 3D (different objects clicked in the two cameras, or outside the grid).
    Its columns may start above the table (an object standing on another). Only its BASE columns count: those that
    start at the table if it stands on the table (as before), else within BASE_BAND of its low end (20th percentile of
    the columns' lowest cells). Columns that start higher are
    the floating part of its own hull (in front of it, inside one camera's outline only); counting them moved a
    half-hidden can's centre by 6 cm (2026-12-14). bottom: that low end, 0 within ON_TABLE of the table; height: 90th
    percentile of the base columns' tops (m above the table)."""
    bot, top = grid.spans([finish_mask(m) for m in masks], gap)
    comps = grid.objects(top - bot, min_h=grid.cell, min_cells=1)
    if not comps:
        return None
    o = max(comps, key=lambda c: len(c["cells"]))
    i, j = (np.round((o["cells"] - [grid.xs[0], grid.ys[0]]) / grid.cell).astype(int)).T
    low = float(np.percentile(bot[i, j], 20))
    on_table = low < ON_TABLE and (bot[i, j] == 0).any()
    base = bot[i, j] == 0 if on_table else bot[i, j] <= low + BASE_BAND  # on the table: the same rule as before
    i, j, cells = i[base], j[base], o["cells"][base]
    xy = cells.mean(0)
    bottom = 0.0 if on_table or low < ON_TABLE else low
    height = float(np.percentile(top[i, j], 90))
    P = np.array([xy[0], xy[1], table_z + (bottom + height) / 2])
    widths = [row_width_px(m) * float((P - c.C) @ c.R_cd[:, 2]) / c.fx for m, c in zip(masks, cams)]
    return {"xy": xy, "bottom": bottom, "height": height, "widths": widths, "size": max(widths), "cells": cells}


def rest_on_supports(geoms, frame):
    """An obstacle whose centre is over another obstacle's footprint, and which reaches higher than it, is set to rest
    on it: its bottom becomes the highest such top. Decided by footprint, not by the measured bottom (which for a can on
    a 4 cm book read only ~2 cm, at the edge of ON_TABLE). The sim's obstacles fall under gravity, so a box left
    floating, or overlapping the one below, would move when the arm runs. geoms[0] (the can) is not moved."""
    obs = list(range(1, len(geoms)))
    for k in sorted(obs, key=lambda k: geoms[k]["height"]):
        g = geoms[k]
        c = frame.to_robot(g["xy"])
        tops = [geoms[m]["height"] for m in obs if m != k and geoms[m]["height"] < g["height"]
                and np.all(np.abs(frame.to_robot(geoms[m]["xy"]) - c) <= geoms[m]["size"] / 2)]
        if tops:
            g["measured_bottom"], g["on"] = g["bottom"], True
            g["bottom"] = max(tops)
            g["height"] = max(g["height"], g["bottom"] + CELL)
    return geoms


def build_scene_sam(geoms, frame, session):
    """Per-object geometries (geoms[0] = the can) -> scene dict in the robot frame. Obstacles are squares of side
    max(width A, width B), aligned with the robot frame."""
    geoms = rest_on_supports(geoms, frame)
    can = geoms[0]
    obstacles = []
    for i, g in enumerate(geoms[1:]):
        c = frame.to_robot(g["xy"])
        b, h, half = g["bottom"], g["height"], g["size"] / 2
        obstacles.append({"name": f"obj{i + 1}", "centre": [float(c[0]), float(c[1]), (b + h) / 2],
                          "half_size": [half, half, (h - b) / 2], "desk_xy": g["xy"].tolist(),
                          "widths_m": g["widths"], "bottom_m": b, "height_m": h,
                          **({"measured_bottom_m": g["measured_bottom"], "rests_on_another": g["on"]}
                             if "measured_bottom" in g else {})})
    jr = frame.to_robot(can["xy"])
    return {"type": "scene", "method": "sam-per-object", "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "calib": str(session),
            "jar": {"xy": jr.tolist(), "desk_xy": can["xy"].tolist(), "widths_m": can["widths"],
                    "height_m": can["height"]},
            "obstacles": obstacles, "move": {"robot_dir": [0.0, 1.0], "dist_m": MOVE_DIST},
            "robot": frame.as_dict()}


# ---- detection and display ----
def foreground(gray, background, cutoff):
    """Raw foreground mask: thresholded difference from the background, cleaned (no hole fill, no growth)."""
    if background is None:
        return np.zeros_like(gray)
    img = cv2.GaussianBlur(gray, (5, 5), 0).astype(np.float32)
    gain = (np.median(img[::8, ::8]) + 1.0) / (np.median(background[::8, ::8]) + 1.0)
    diff = np.clip(np.abs(img - background * gain), 0, 255).astype(np.uint8)
    _, mask = cv2.threshold(diff, cutoff, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL, iterations=2)


def finish_mask(raw, fill=True):
    """Raw mask -> the mask the grid uses: holes filled (if fill), then grown by MASK_GROW px."""
    mask = fill_holes(raw) if fill else raw
    return cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * MASK_GROW + 1,) * 2))


def height_image(H, seen, objects, grid, scale=4, top=0.30):
    """Height map (nx, ny), m -> colour image seen from above (desk x right, y up): black = 0, red = `top` or more,
    grey = not seen by both cameras. Each object's 90th-percentile height is written next to it."""
    v = np.clip(H / top * 255, 0, 255).astype(np.uint8).T[::-1]
    img = cv2.applyColorMap(v, cv2.COLORMAP_TURBO)
    img[H.T[::-1] <= 0] = (0, 0, 0)
    img[~seen.T[::-1]] = (60, 60, 60)
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    ny = H.shape[1]
    for o in objects:
        i = int(round((o["xy"][0] - grid.xs[0]) / grid.cell))
        j = int(round((o["xy"][1] - grid.ys[0]) / grid.cell))
        cv2.putText(img, f"{o['height'] * 100:.1f}cm", ((i + 4) * scale, (ny - 1 - j) * scale),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(img, f"height: black 0, red >= {top * 100:.0f} cm, grey = not seen by both", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


def outline(cam, obj, table_z=TABLE_Z):
    """Pixel bounding box of an object's 3D box in one camera, or None."""
    (x0, y0), (x1, y1) = obj["cells"].min(0) - CELL / 2, obj["cells"].max(0) + CELL / 2
    P = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (table_z, table_z + obj["height"])])
    uv, front = cam.project(P)
    if not front.all():
        return None
    (u0, v0), (u1, v1) = uv.min(0), uv.max(0)
    return int(u0), int(v0), int(u1), int(v1)


def draw_map(cams, frame, grid, objects, jar_tag, sent=(), size=400):
    pts = np.array([cams[0].C[:2], cams[1].C[:2], frame.base, [0, 0]])
    lo, hi = pts.min(0) - 0.9, pts.max(0) + 0.9
    sc = (size - 20) / (hi - lo).max()

    def px(p):  # desk x right, desk y up
        return int(10 + (p[0] - lo[0]) * sc), int(size - 10 - (p[1] - lo[1]) * sc)
    img = np.full((size, size, 3), 30, np.uint8)
    cv2.rectangle(img, px([grid.xs[0], grid.ys[0]]), px([grid.xs[-1], grid.ys[-1]]), (60, 60, 60), 1)
    for r in REACH:
        cv2.circle(img, px(frame.base), int(r * sc), (90, 90, 90), 1)
    cv2.circle(img, px(frame.base), 8, (255, 200, 100), -1)
    cv2.putText(img, "robot", px(frame.base + [0.03, 0.03]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 100), 1)
    cv2.drawMarker(img, px([0, 0]), (120, 120, 120), cv2.MARKER_CROSS, 12, 1)
    for c in cams:
        u, v = px(c.C)
        cv2.rectangle(img, (u - 5, v - 5), (u + 5, v + 5), (200, 200, 200), -1)
        cv2.putText(img, c.name, px(c.C[:2] + [0.03, 0.03]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    if jar_tag is not None:  # where the carried can goes: tall obstacles here get the path rejected
        a = np.asarray(jar_tag, float)
        b = a + frame.y * MOVE_DIST
        band = img.copy()
        cv2.line(band, px(a), px(b), (60, 60, 200), max(2, int(0.10 * sc)))
        cv2.addWeighted(band, 0.6, img, 0.4, 0, img)
        cv2.arrowedLine(img, px(a + frame.y * MOVE_DIST * 0.6), px(b), (90, 90, 255), 2, tipLength=0.3)
        cv2.putText(img, "move", px((a + b) / 2 + frame.x * 0.08), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (120, 120, 255), 1)
    for k, g in enumerate(sent):  # the footprints last sent (square, robot-aligned)
        h = g["size"] / 2
        sq = [g["xy"] + sx * h * frame.x + sy * h * frame.y for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        cv2.polylines(img, [np.array([px(p) for p in sq], np.int32)], True, OBJ_COLOURS[k % len(OBJ_COLOURS)], 2)
    for o in objects:
        is_jar = jar_tag is not None and np.linalg.norm(o["xy"] - jar_tag) < 0.08
        col = (255, 120, 0) if is_jar else (0, 200, 0)
        for xy in o["cells"]:
            cv2.circle(img, px(xy), 1, col, -1)
        cv2.putText(img, f"{o['height'] * 100:.0f}cm", px(o["xy"] + [0.05, -0.05]), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (220, 220, 220), 1)
    return img


def new_run_dir():
    """A new runs/<time>-scene folder; never reuses one (two sends in the same second get -2, -3, ...)."""
    base = ROOT / "runs" / f"{time.strftime('%Y%m%d-%H%M%S')}-scene"
    out, n = base, 1
    while out.exists():
        n += 1
        out = base.with_name(f"{base.name}-{n}")
    out.mkdir(parents=True)
    return out


def save_detection(out, grays, backgrounds, raws, masks, H, objects, grid, view, settings, args, jar_tag, why,
                   extra=None):
    """Write what the detector saw on this send (see the module docstring for the file list)."""
    for name, gray, bg, raw, mask in zip(("camA", "camB"), grays, backgrounds, raws, masks):
        cv2.imwrite(str(out / f"{name}.png"), gray)
        if bg is not None:
            cv2.imwrite(str(out / f"{name}_bg.png"), np.clip(bg, 0, 255).astype(np.uint8))
        cv2.imwrite(str(out / f"{name}_mask_raw.png"), raw)
        cv2.imwrite(str(out / f"{name}_mask.png"), mask)
    np.save(out / "heights.npy", H)
    cv2.imwrite(str(out / "heights.png"), height_image(H, grid.seen, objects, grid))
    cv2.imwrite(str(out / "view.png"), view)
    meta = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "calib": str(args.calib), "cutoff": settings["cutoff"],
            "min_height_m": settings["min_h"] / 100, "fill": settings["fill"],
            "gap_cells": GAP_CELLS if settings["fill"] else 0, "mask_grow_px": MASK_GROW, "table_z": args.table_z,
            "cell_m": grid.cell, "grid_x0_y0": [float(grid.xs[0]), float(grid.ys[0])],
            "heights_npy": "heights.npy: (nx, ny) m, index [i, j] = desk (grid_x0 + i*cell, grid_y0 + j*cell)",
            "jar_tag_desk_xy": None if jar_tag is None else [float(v) for v in jar_tag],
            "sent": why is None, "why_not_sent": why,
            "objects": [{"desk_xy": o["xy"].tolist(), "n_cells": len(o["cells"]),
                         "span_m": (np.ptp(o["cells"], axis=0) + grid.cell).tolist(), "height_m": o["height"],
                         "max_height_m": float(H[np.round((o["cells"][:, 0] - grid.xs[0]) / grid.cell).astype(int),
                                                 np.round((o["cells"][:, 1] - grid.ys[0]) / grid.cell).astype(int)]
                                               .max())}
                        for o in objects]}
    if extra:
        meta.update(extra)
    (out / "detect.json").write_text(json.dumps(meta, indent=2))


class ClickSegmenter:
    """SAM 2 on frozen frames: the user clicks each object (can first) in both cameras; returns per-object masks."""
    SCALE, BAR = 0.5, 64

    def __init__(self, weights):
        import torch
        from ultralytics import SAM
        path = Path(weights) if Path(weights).is_absolute() else MODELS / weights
        if not path.exists():
            raise SystemExit(f"{path} not found (download: cd models && python -c \"from ultralytics.utils.downloads "
                             f"import attempt_download_asset; attempt_download_asset('{path.name}')\")")
        self.device = "mps" if torch.backends.mps.is_available() else "cpu"
        t = time.perf_counter()
        self.model = SAM(str(path))
        self.mask(np.zeros((800, 1280, 3), np.uint8), [(640, 400)], [])  # warm-up: the first call is slow
        print(f"SAM 2 {path.name} on {self.device}, ready in {time.perf_counter() - t:.1f} s")

    def mask(self, img, pos, neg):
        pts = [list(p) for p in pos] + [list(p) for p in neg]
        r = self.model(img, points=[pts], labels=[[1] * len(pos) + [0] * len(neg)], device=self.device,
                       verbose=False)[0]
        return (r.masks.data[0].cpu().numpy() > 0.5).astype(np.uint8) * 255

    def run(self, grays, win="click the objects: CAN first (SPACE send, ESC cancel)"):
        """grays: frozen (camA, camB) frames. Returns (objects, canvas) or (None, canvas) if cancelled; each object is
        {"pos": [[A pts], [B pts]], "neg": [...], "mask": [mask A, mask B]} with full-resolution pixels."""
        imgs = [cv2.cvtColor(g, cv2.COLOR_GRAY2BGR) for g in grays]
        h, w = grays[0].shape
        sw, sh = int(w * self.SCALE), int(h * self.SCALE)
        new = lambda: {"pos": [[], []], "neg": [[], []], "mask": [None, None], "order": []}
        objs, k, status, events = [new()], 0, "", []
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(win, lambda ev, x, y, fl, pa: events.append((ev, x, y))
                             if ev in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN) else None)

        def label(i):
            return "CAN" if i == 0 else f"obstacle {i}"

        def update(o, ci):
            o["mask"][ci] = self.mask(imgs[ci], o["pos"][ci], o["neg"][ci]) if o["pos"][ci] else None

        def draw():
            panes = []
            for ci in range(2):
                v = imgs[ci].copy()
                for i, o in enumerate(objs):
                    col = np.array(OBJ_COLOURS[i % len(OBJ_COLOURS)])
                    if o["mask"][ci] is not None:
                        m = o["mask"][ci] > 0
                        v[m] = (0.55 * v[m] + 0.45 * col).astype(np.uint8)
                        ys, xs = np.nonzero(m)
                        cv2.putText(v, label(i), (int(xs.min()), max(20, int(ys.min()) - 8)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, tuple(int(c) for c in col), 2)
                    for p in o["pos"][ci]:
                        cv2.circle(v, p, 9, tuple(int(c) for c in col), -1)
                        cv2.circle(v, p, 9, (0, 0, 0), 2)
                    for p in o["neg"][ci]:
                        cv2.drawMarker(v, p, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 22, 4)
                v = cv2.resize(v, (sw, sh), interpolation=cv2.INTER_AREA)
                cv2.putText(v, ("camA" if ci == 0 else "camB"), (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                panes.append(v)
            bar = np.full((self.BAR, 2 * sw, 3), 25, np.uint8)
            cv2.putText(bar, f"object {k + 1} = {label(k)}: left-click it in camA AND camB (right-click = not this)",
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, tuple(int(c) for c in OBJ_COLOURS[k % len(OBJ_COLOURS)]), 2)
            cv2.putText(bar, "n next object   u undo   SPACE send   ESC cancel    " + status, (10, 52),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
            return np.vstack([bar, np.hstack(panes)])

        while True:
            canvas = draw()
            cv2.imshow(win, canvas)
            key = cv2.waitKey(30) & 0xFF
            while events:
                ev, x, y = events.pop(0)
                if y < self.BAR:
                    continue
                ci = 0 if x < sw else 1
                p = (int((x - ci * sw) / self.SCALE), int((y - self.BAR) / self.SCALE))
                kind = "pos" if ev == cv2.EVENT_LBUTTONDOWN else "neg"
                objs[k][kind][ci].append(p)
                objs[k]["order"].append((kind, ci))
                update(objs[k], ci)
                status = ""
            if key == ord("u") and objs[k]["order"]:
                kind, ci = objs[k]["order"].pop()
                objs[k][kind][ci].pop()
                update(objs[k], ci)
            elif key == ord("n"):
                if all(m is not None for m in objs[k]["mask"]):
                    objs.append(new())
                    k += 1
                    status = ""
                else:
                    status = f"click {label(k)} in BOTH cameras first"
            elif key in (ord(" "), 13):
                done = [o for o in objs if o["order"]]
                half = [label(i) for i, o in enumerate(objs) if o["order"] and any(m is None for m in o["mask"])]
                if half:
                    status = f"{', '.join(half)}: needs a click in both cameras"
                elif not done or objs[0]["mask"][0] is None:
                    status = "click the CAN first"
                else:
                    cv2.destroyWindow(win)
                    return done, draw()
            elif key == 27:
                cv2.destroyWindow(win)
                return None, canvas


def main():
    import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
    from bouncer.vision.camera import HEIGHT, WIDTH, open_pair, stats_text

    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True, help="calib/<session> with calibration.toml and world_frame.npz")
    ap.add_argument("--robot-side", choices=["left", "right"], default="left",
                    help="side of the scene the virtual robot stands on, seen from behind the cameras")
    ap.add_argument("--base-dist", type=float, default=0.5, help="robot base to iPad centre, m (%(default)s)")
    ap.add_argument("--port", type=int, default=5007)
    ap.add_argument("--table-z", type=float, default=TABLE_Z,
                    help="tabletop height in the desk frame, m: minus the iPad's thickness in its case (%(default)s)")
    ap.add_argument("--sam", default="sam2_t.pt", help="SAM 2 weights in models/ (%(default)s; sam2_s.pt is larger)")
    args = ap.parse_args()

    seg = ClickSegmenter(args.sam)

    cams = load_calib(args.calib)
    frame = RobotFrame(cams, args.robot_side, args.base_dist)
    for c in cams:
        print(f"{c.name} at {np.round(c.C, 3)} m (desk frame)")
    print(f"robot base at {np.round(frame.base, 3)} m (desk frame), facing the iPad centre")
    grid = OccupancyGrid(cams, table_z=args.table_z)
    print(f"occupancy grid {grid.shape[0]} x {grid.shape[1]} x {grid.shape[2]} cells of {CELL * 100:.0f} cm; "
          f"{grid.seen.mean():.0%} of its table area is seen by both cameras")
    settings = {"cutoff": 30, "min_h": int(MIN_H * 100), "fill": True}
    devs = open_pair()
    backgrounds = [None, None]
    jar_tag, sent_geoms, info, t_log = None, [], "s: click the can, then each obstacle, in both cameras", 0.0
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    win = "scene_detect (s click objects + send, b background, n clear, f fill on/off, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("cutoff", win, settings["cutoff"], 120, lambda x: settings.update(cutoff=max(1, x)))
    cv2.createTrackbar("min height cm", win, settings["min_h"], 30, lambda x: settings.update(min_h=max(1, x)))
    try:
        while True:
            grays, raws, masks = [], [], []
            for i, dev in enumerate(devs):
                gray = dev.latest()[2]
                gray = np.zeros((HEIGHT, WIDTH), np.uint8) if gray is None else gray
                grays.append(gray)
                raws.append(foreground(gray, backgrounds[i], settings["cutoff"]))
                masks.append(finish_mask(raws[-1], settings["fill"]))
            H = grid.heights(masks, GAP_CELLS if settings["fill"] else 0)
            objects = grid.objects(H, settings["min_h"] / 100)
            if time.perf_counter() - t_log > 1.0 and backgrounds[0] is not None:  # diagnostics for the log
                t_log = time.perf_counter()
                print(f"{len(objects)} object(s): " + " ".join(
                    f"(desk {o['xy'][0]:+.2f},{o['xy'][1]:+.2f} {len(o['cells'])} cells h{o['height'] * 100:.0f}cm)"
                    for o in objects))

            rows = []
            for i, dev in enumerate(devs):
                img = cv2.cvtColor(cv2.resize(grays[i], None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                for o in objects:
                    box = outline(cams[i], o, args.table_z)
                    if box:
                        is_jar = jar_tag is not None and np.linalg.norm(o["xy"] - jar_tag) < 0.08
                        u0, v0, u1, v1 = (b // 2 for b in box)
                        cv2.rectangle(img, (u0, v0), (u1, v1), (255, 120, 0) if is_jar else (0, 200, 0), 2)
                bg = "  bg" if backgrounds[i] is not None else "  no bg"
                cv2.putText(img, stats_text(dev) + bg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                msk = cv2.cvtColor(cv2.resize(masks[i], None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                rows.append(np.hstack([img, msk]))
            cams_view = np.vstack(rows)
            preview_jar = jar_tag
            if preview_jar is None and objects:  # before the first send: the object nearest the iPad centre
                preview_jar = min(objects, key=lambda o: np.linalg.norm(o["xy"]))["xy"]
            mp = draw_map(cams, frame, grid, objects, preview_jar, sent_geoms)
            side = np.zeros((cams_view.shape[0], mp.shape[1], 3), np.uint8)
            side[:mp.shape[0]] = mp
            for k, o in enumerate(objects[:12]):
                r = frame.to_robot(o["xy"])
                span = (np.ptp(o["cells"], axis=0) + CELL) * 100
                cv2.putText(side, f"robot ({r[0]:+.2f},{r[1]:+.2f})  {span[0]:.0f}x{span[1]:.0f} cm  h{o['height'] * 100:.0f} cm",
                            (8, mp.shape[0] + 22 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)
            view = np.hstack([cams_view, side])
            cv2.putText(view, "fill on" if settings["fill"] else "fill OFF", (view.shape[1] - 110, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(view, info, (10, view.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow(win, view)

            key = cv2.waitKey(30) & 0xFF
            if key == ord("b"):
                backgrounds = [cv2.GaussianBlur(g, (5, 5), 0).astype(np.float32) for g in grays]
                info = "background stored (preview only); s: click the can, then each obstacle"
                print(info)
            elif key == ord("n"):
                backgrounds = [None, None]
                info = "background cleared"
                print(info)
            elif key == ord("f"):
                settings["fill"] = not settings["fill"]
                info = f"hole fill and gap bridging {'on' if settings['fill'] else 'OFF'}"
                print(info)
            elif key == ord("s"):
                frozen = [g.copy() for g in grays]
                clicked, canvas = seg.run(frozen)
                if clicked is None:
                    info = "s cancelled: nothing sent or saved"
                    print(info)
                    continue
                geoms, why = [], None
                for k, ob in enumerate(clicked):
                    g = object_geometry(cams, grid, ob["mask"], args.table_z)
                    name = "can" if k == 0 else f"obstacle {k}"
                    if g is None:
                        why = f"{name}: its two masks don't meet in 3D (a different object clicked in each camera?)"
                        break
                    geoms.append(g)
                    r = frame.to_robot(g["xy"])
                    print(f"  {name}: desk ({g['xy'][0]:+.3f},{g['xy'][1]:+.3f}) robot ({r[0]:+.3f},{r[1]:+.3f}) m, "
                          f"widths A {g['widths'][0] * 100:.1f} B {g['widths'][1] * 100:.1f} cm, "
                          f"height {g['height'] * 100:.0f} cm" + (f", bottom {g['bottom'] * 100:.0f} cm (raised)"
                                                                   if g["bottom"] > 0 else ""))
                for i in range(len(geoms)):
                    for j in range(i + 1, len(geoms)):
                        dist = np.linalg.norm(geoms[i]["xy"] - geoms[j]["xy"])
                        print(f"  {i}-{j}: centres {dist * 100:.1f} cm apart, edges "
                              f"{(dist - geoms[i]['size'] / 2 - geoms[j]['size'] / 2) * 100:.1f} cm")
                scene = None if why else build_scene_sam(geoms, frame, args.calib)
                out = new_run_dir()
                extra = {"method": "sam-per-object", "sam_weights": args.sam, "objects_sam": [
                    {"name": "can" if k == 0 else f"obj{k}", "clicks_pos": ob["pos"], "clicks_neg": ob["neg"],
                     **({"desk_xy": g["xy"].tolist(), "widths_m": g["widths"], "size_m": g["size"],
                         "bottom_m": g["bottom"], "height_m": g["height"], "n_cells": len(g["cells"])} if k < len(geoms) else {})}
                    for k, (ob, g) in enumerate(zip(clicked, geoms + [None] * len(clicked)))]}
                save_detection(out, frozen, backgrounds, raws, masks, H, objects, grid, view, settings, args,
                               geoms[0]["xy"] if geoms else None, why, extra)
                cv2.imwrite(str(out / "clicks.png"), canvas)
                for k, ob in enumerate(clicked):
                    for ci, cname in enumerate(("camA", "camB")):
                        cv2.imwrite(str(out / f"obj{k}_{cname}.png"), ob["mask"][ci])
                if scene is None:
                    info = f"not sent: {why} (saved {out.name})"
                else:
                    (out / "scene.json").write_text(json.dumps(scene, indent=2))
                    sock.sendto(json.dumps(scene).encode(), ("127.0.0.1", args.port))
                    jar_tag, sent_geoms = geoms[0]["xy"], geoms
                    info = f"sent: can + {len(scene['obstacles'])} obstacle(s), saved {out.name}"
                print(info)
            elif key == ord("q"):
                break
    finally:
        for d in devs:
            d.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
