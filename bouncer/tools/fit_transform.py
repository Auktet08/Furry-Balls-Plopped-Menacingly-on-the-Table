"""Fit the tracker-to-base transform (bouncer/vision/transform.py) from matched point pairs, for the vision process.

    .venv/bin/python -m bouncer fit-transform pairs.csv --out calib/tracker_to_base.json [--max-rms-mm 5] [--force]
    .venv/bin/python -m bouncer fit-transform --median runs/<take> [runs/<take> ...]   # each take's tracker point

pairs.csv has one row per pose and the columns tracker_x, tracker_y, tracker_z, base_x, base_y, base_z (m). Other
columns (a pose name, the joint angles) are ignored, and lines starting with # are skipped, so the file can carry the
lab notes. The fit is Kabsch (rotation + translation, no scale). It prints each pair's residual and its leave-one-out
error (the pair against a fit of the others: the honest "how far off is a new point" number, and the one that shows
a bad pair, which pulls the full fit towards itself), the rms, and the rotation's tilt and yaw. It writes nothing if
the rms is above --max-rms-mm (default 5 mm, the calibration error the sim's drop sets were run with) unless --force.

Lab procedure (the Lite 6 with the paddle mounted, both cameras running, ~20 minutes):

  1. Ring: tape a ring at the face centre (the blade's centre, where bouncer/scene.py puts the paddle_face site): an
     O-ring or a loop of tape about 2 mm high with a 20-30 mm hole. The 40 mm ball sits in it touching the face, so
     its centre is the face centre plus 20 mm along the face normal. A ring higher than ~2.5 mm holds the ball off
     the face and that offset becomes an error.
  2. Tracker: .venv-calib/bin/python -m bouncer track --label calib. Set the background (b) with the ball out of
     view, then put it in the ring. The camB delay lock doesn't matter for a still ball.
  3. Poses: move the arm (UFACTORY Studio, or the SDK in mode 0, slowly) through 6-10 poses around the working face
     centre (ControlConfig.face_nominal, [0, 0.40, 0.25]), e.g. the corners of a box x -0.10..+0.10, y 0.32..0.46,
     z 0.18..0.32 m: different heights, never all on one line or one level. Keep the face level and the handle at the
     working heading (ControlConfig.handle_heading_deg, 45 deg) at every pose. Then the ball stays in the ring, and
     a mount offset the MuJoCo model doesn't know moves every base point by the same amount, which the fit takes
     into its translation; the control loop places the paddle through the same model, so the offset cancels between
     where it sees the ball and where it puts the face (exactly when level, nearly at the few degrees of tilt in
     play). Keep the ball in both cameras' views, and clear of the cell's keep-out boxes
     (workspace_bounds/bounds.yaml).
  4. At each pose, once the arm is still: SPACE in track3d, ~2 s, SPACE again (a take in runs/). Read the joint
     angles: XArmAPI(ip).get_servo_angle(is_radian=True)[1][:6] (xarm-python-sdk). Write down the take and q.
  5. Tracker side: python -m bouncer fit-transform --median runs/<take> prints the take's median accepted point as
     tracker_x,tracker_y,tracker_z, and its spread. Over ~2 mm means the ball or the arm moved, or a misdetection:
     redo that pose.
  6. Base side: the ball centre from forward kinematics (in .venv, which has MuJoCo),
         from bouncer.bounce.config import PhysicsConfig; from bouncer.scene import Arm, model_for
         p, Rf = Arm(model_for(PhysicsConfig())).fk(q)       # face centre, rotation (column 2 = face normal)
         ball = p + 0.020 * Rf[:, 2]                         # ball radius along the normal
     At the first pose, cross-check the model against the arm: with the arm's TCP offset set to the face centre
     (what bouncer/robot/lite6.py's connect() sets, from tcp_offset_from_model), XArmAPI.get_position() should read
     p in mm within ~1 mm. If it doesn't, the model's joint zeros or mount differ from the arm's
     (bouncer/tools/lite6_check.py compares the joints): fix that first, the controller uses the same FK.
  7. Fit: put the pairs in pairs.csv and run the first command. Expect an rms of 1-3 mm (tracker noise is ~1 mm per
     axis). A pair whose leave-one-out error stands out from the others is a bad pose: redo or delete it, refit. The
     tilt should be small if the calibration board lay flat on a level table.
  8. Use it: python -m bouncer send live --transform calib/tracker_to_base.json. Put the ball back in the ring at
     one more pose: the "first point sent" line (base frame, mm) should match that pose's FK ball centre within a
     few mm.

The transform belongs to one stereo calibration (track3d's --session, in calib/, which is not in git) and one camera
placement: refit after either changes, or after the arm's base moves.
"""

import argparse
import csv
import math
import time

import numpy as np

from bouncer import paths
from bouncer.vision.track_file import take_points
from bouncer.vision.transform import fit_from_points

COLUMNS = ("tracker_x", "tracker_y", "tracker_z", "base_x", "base_y", "base_z")


def read_pairs(path):
    """-> (p_tracker, p_base), each N x 3 (m). Raises ValueError naming the line of a bad row or a missing column."""
    with open(path, newline="") as f:
        lines = [(n, line) for n, line in enumerate(f, 1) if line.strip() and not line.lstrip().startswith("#")]
    if not lines:
        raise ValueError(f"{path}: no rows")
    reader = csv.DictReader([line for _, line in lines], skipinitialspace=True)
    header = [h.strip() for h in reader.fieldnames]
    missing = [c for c in COLUMNS if c not in header]
    if missing:
        raise ValueError(f"{path}: missing columns {missing} (has {header})")
    reader.fieldnames = header
    rows = []
    for (n, _), row in zip(lines[1:], reader):
        try:
            rows.append([float(row[c]) for c in COLUMNS])
        except (TypeError, ValueError):
            raise ValueError(f"{path} line {n}: need six numbers in {list(COLUMNS)}, got {row}") from None
    X = np.array(rows, float).reshape(-1, 6)
    return X[:, :3], X[:, 3:]


def leave_one_out(A, B):
    """Each pair's distance from where a fit of the other pairs puts it (m); NaN where the others can't be fitted
    (fewer than 3 left, or on one line)."""
    err = np.full(len(A), np.nan)
    if len(A) < 4:
        return err
    for i in range(len(A)):
        keep = np.arange(len(A)) != i
        try:
            T = fit_from_points(A[keep], B[keep])
        except ValueError:
            continue
        err[i] = np.linalg.norm(T.apply(A[i]) - B[i])
    return err


def take_median(take):
    """A take's median accepted point (tracker frame, m), the point count, and the largest per-axis spread (m, the
    90th percentile of |p - median|): a still ball should spread ~1 mm."""
    _, P = take_points(take)
    med = np.median(P, axis=0)
    return med, len(P), float(np.max(np.percentile(np.abs(P - med), 90, axis=0)))


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer fit-transform", description=__doc__.split("\n\n")[0])
    ap.add_argument("pairs", nargs="?", help="CSV of matched points (columns above)")
    ap.add_argument("--out", default=str(paths.CALIB / "tracker_to_base.json"),
                    help="where to write the transform (default: %(default)s)")
    ap.add_argument("--max-rms-mm", type=float, default=5.0, help="refuse to write above this rms, mm")
    ap.add_argument("--force", action="store_true", help="write even above --max-rms-mm")
    ap.add_argument("--median", nargs="+", metavar="TAKE", help="print each take's median point and stop")
    a = ap.parse_args(argv)

    if a.median:
        print("tracker_x,tracker_y,tracker_z   # take, points, spread")
        for take in a.median:
            try:
                med, n, spread = take_median(take)
            except (OSError, ValueError) as e:
                raise SystemExit(f"fit_transform: {take}: {e}") from None
            flag = "   <- moved or misdetected?" if spread > 0.002 else ""
            print(f"{med[0]:.5f},{med[1]:.5f},{med[2]:.5f}   # {take}, {n} points, spread {spread*1000:.1f} mm{flag}")
        return None
    if not a.pairs:
        ap.error("give a pairs CSV, or --median with take folders")

    try:
        A, B = read_pairs(a.pairs)
        T = fit_from_points(A, B)
    except ValueError as e:
        raise SystemExit(f"fit_transform: {e}") from None
    res = np.linalg.norm(T.apply(A) - B, axis=1)
    loo = leave_one_out(A, B)
    print(f"{len(A)} pairs from {a.pairs}")
    print("  row   residual mm (x y z)        |r| mm   leave-one-out mm")
    for i, (r, n, lo) in enumerate(zip(T.apply(A) - B, res, loo), 1):
        print(f" {i:4d}   {r[0]*1000:+6.2f} {r[1]*1000:+6.2f} {r[2]*1000:+6.2f}   {n*1000:6.2f}   "
              + ("-" if np.isnan(lo) else f"{lo*1000:6.2f}"))
    tilt = math.degrees(math.acos(np.clip(T.R[2, 2], -1.0, 1.0)))
    yaw = math.degrees(math.atan2(T.R[1, 0], T.R[0, 0]))
    print(f"rms {T.rms_m*1000:.2f} mm, max {res.max()*1000:.2f} mm"
          + ("" if np.all(np.isnan(loo)) else f", leave-one-out max {np.nanmax(loo)*1000:.2f} mm"))
    print(f"tracker z is {tilt:.1f} deg from base z (small if the board lay flat); tracker x is {yaw:.1f} deg from "
          f"base x about z; t = {np.round(T.t, 4).tolist()} m")

    if T.rms_m * 1000 > a.max_rms_mm and not a.force:
        raise SystemExit(f"fit_transform: rms {T.rms_m*1000:.2f} mm is above --max-rms-mm {a.max_rms_mm:g}: not "
                         f"written (redo the worst pairs, or --force)")
    T.source = (f"fit_from_points: {len(A)} pairs from {a.pairs}, rms {T.rms_m*1000:.2f} mm, "
                f"{time.strftime('%Y-%m-%d %H:%M')}")
    T.save(a.out)
    print(f"wrote {a.out}")
    return T


if __name__ == "__main__":
    main()
