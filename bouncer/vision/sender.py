"""Process 1: the vision sender. Runs the stereo tracker (spike/track3d.py) at camera rate (~120 Hz), maps each
triangulated point into the robot base frame, drops outliers, and fires one UDP packet per point at the control
process (bouncer/ball_link.py). No control work here, no waiting on the receiver.

    .venv-calib/bin/python -m bouncer send live --transform calib/tracker_to_base.json [track3d options]
    .venv/bin/python -m bouncer send replay runs/<track3d take> --transform ... [--delay-ms 12] [--repeat 3]

    live    spike/track3d.py's live mode, unchanged: its window and keys work as usual. Its Tracker3D is swapped for
            a subclass that also sends every accepted point. Options this script doesn't know (--label, --session,
            --b-delay-ms, --video, ...) go to track3d.
    replay  a recorded take's accepted points, re-stamped onto the current clock and each sent --delay-ms after its
            capture time (the live tracker waits one to two frames for camB before it pairs a point). Between repeats
            it pauses 1 s, so the control loop sees the track go stale and starts a new episode.

Pseudocode (the design notes):

    for each new triangulated point (t_cap, p_tracker):
        p_base = R @ p_tracker + t                      # tracker -> gravity-aligned base frame
        if in_bounce_volume(p_base):                    # basic outlier rejection before transmitting
            send(t_cap, p_base)

The transform: --transform FILE (bouncer/vision/transform.py; fitted in the lab with bouncer/tools/fit_transform.py), else --shift TX TY
TZ, the tracker point that lands on the nominal face centre with the board's axes taken as the base's (default 0 0 0,
the board centre; good enough for the ghost at home, not for the arm). The bounce volume is a box around the nominal
face centre (ControlConfig.face_nominal, or --config's), the same point the control process parks at.

Capture times are track3d's (taken when a frame is decoded, so late by the camera's glass-to-decode latency;
--stamp-latency-ms takes a measured latency off every stamp), on this process's time.perf_counter clock. Each packet
also carries its send time, and the control process maps both onto its own clock (bouncer/ball_link.py), so the two
processes may run on different clocks: Windows and WSL2, say. --host sends to another address than 127.0.0.1 (the
WSL2 VM's in NAT networking mode, with `bouncer live --bind 0.0.0.0`).

At the end it prints each point's age at send: from its frame stamp to the UDP send, i.e. the tracker's wait for
camB's frames plus processing. The sim's camera.latency is the glass-to-stamp latency plus this age.

Only the standard library, numpy and the package's plain modules, so it runs in either venv (.venv-calib has the camera
stack that live mode needs).
"""

import argparse
import collections
import importlib.util
import json
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from bouncer import paths
from bouncer.ball_link import PORT, BallSender
from bouncer.vision.transform import RigidTransform
from bouncer.config import ControlConfig, RunConfig, load_config

ROOT = paths.ROOT
TRACK3D = ROOT / "spike" / "track3d.py"


@dataclass
class BounceVolume:
    """The box a real ball point must be in, around the nominal face centre (base frame, m): wide sideways, from a
    little below the face to well above the highest drop. Anything else is a misdetection (a hand, a sleeve, a
    reflection), or the ball being carried to the drop point, which the control loop has no use for either."""
    centre: tuple = field(default_factory=lambda: tuple(ControlConfig().face_nominal))
    half_xy: float = 0.30             # m, either side of the centre in base x and in base y
    below: float = 0.15               # m below the nominal face height (a ball under the face is past saving)
    above: float = 1.00               # m above it (target apex 0.25 m; hand drops start a little higher)

    def contains(self, p):
        """True if p (base frame, m) is inside. False for NaN."""
        d = np.asarray(p, float) - np.asarray(self.centre, float)
        return bool(abs(d[0]) <= self.half_xy and abs(d[1]) <= self.half_xy and -self.below <= d[2] <= self.above)


class VisionSender:
    """What the tracker calls for every accepted point. sender: anything with send(t_cap, p_base) (a BallSender)."""

    WARN_EVERY_S = 5.0                # at most one "outside the volume" note per this long, so a bad transform shows
                                      # in the terminal without flooding it

    def __init__(self, transform, volume, sender, stamp_latency=0.0, log=None, clock=time.perf_counter):
        self.transform, self.volume, self.sender = transform, volume, sender
        self.stamp_latency = stamp_latency          # s, taken off every capture stamp
        self.sent = self.rejected = 0
        self.ages = collections.deque(maxlen=100_000)   # s, frame stamp to send, per point sent
        self.log = log if log is not None else _say      # flushed, so the notes show up even through `| tee`
        self.clock = clock
        self._last_warn = -np.inf

    def on_point(self, t_cap, p_tracker):
        """Transform, check the volume, send. t_cap: capture stamp, perf_counter clock, s; p_tracker: tracker
        frame, m. -> True if sent."""
        p_base = self.transform.apply(p_tracker)
        if not self.volume.contains(p_base):
            self.rejected += 1
            now = self.clock()
            if now - self._last_warn >= self.WARN_EVERY_S:
                self._last_warn = now
                self.log(f"send: {self.rejected} point(s) outside the bounce volume so far, latest at base "
                         f"{_mm(p_base)} mm (if every point lands here, check the transform)")
            return False
        if self.sent == 0:
            self.log(f"send: first point sent, base {_mm(p_base)} mm")
        t_send = self.sender.send(t_cap - self.stamp_latency, p_base)
        if t_send is not None:
            self.ages.append(t_send - t_cap)
        self.sent += 1
        return True

    def age_ms(self):
        """{p50, p99, max} of the points' age at send, ms (None before the first point)."""
        if not self.ages:
            return None
        a = 1000 * np.asarray(self.ages)
        return {"p50": float(np.percentile(a, 50)), "p99": float(np.percentile(a, 99)), "max": float(a.max())}


def _say(text):
    print(text, flush=True)


def _mm(p):
    return "(" + " ".join(str(round(1000 * x)) for x in p) + ")"


# ---- replay ---------------------------------------------------------------------------------------------------------

def take_points(take):
    """A take's accepted points (track.csv rows with ok = 1; older takes have no ok column, all their rows count):
    T (s, the take's own clock), P (N x 3, tracker frame, m)."""
    path = Path(take) / "track.csv"
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if "ok" in d.dtype.names:
        d = d[d["ok"] == 1]
    if len(d) == 0:
        raise ValueError(f"{path}: no accepted points")
    return d["t"], np.stack([d["x"], d["y"], d["z"]], 1)


def replay(take, on_point, delay=0.012, repeat=1, clock=time.perf_counter, sleep=time.sleep, lead=0.5, pause=1.0):
    """Play a take's points in real time: each re-stamped onto `clock` (the first point `lead` s from now) and handed
    to on_point(stamp, p) `delay` s after its stamp, the way the live tracker hands them over a frame or two after
    capture. `pause` s between repeats. -> number of points played."""
    T, P = take_points(take)
    for r in range(repeat):
        t0 = clock() + lead
        for t, p in zip(T, P):
            stamp = t0 + (t - T[0])
            wait = stamp + delay - clock()
            if wait > 0:
                sleep(wait)
            on_point(stamp, p)
        if r + 1 < repeat:
            sleep(pause)
    return len(T) * repeat


# ---- live -----------------------------------------------------------------------------------------------------------

def sending_tracker(base, on_point):
    """track3d's Tracker3D, also handing every accepted point (ok: reprojection within REPROJ_MAX) to on_point. The
    points come out of add() in capture order, a frame or two after capture (the wait for camB)."""
    class Sending(base):
        def add(self, cam, t, uv):
            new = super().add(cam, t, uv)
            for q in new:
                if q["ok"]:
                    on_point(q["t"], q["p"])
            return new
    return Sending


def load_track3d():
    """spike/track3d.py as a module, without writing spike/__pycache__ (spike/ stays as it is)."""
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location("track3d", TRACK3D)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def check_track3d_args(argv):
    """Refuse track3d's --replay (or any prefix of it, which track3d's parser would accept): it re-runs the tracker on
    raw 2D detections as fast as it can, with the take's old stamps, so the control loop would get a burst of stale
    points."""
    for a in argv:
        opt = a.split("=", 1)[0]
        if len(opt) > 2 and "--replay".startswith(opt):
            raise SystemExit("bouncer send live: track3d's --replay isn't real time; use `bouncer send replay <take>`")


def live(argv, on_point):
    """Run track3d's main() with argv as its options and the sending tracker in place. track3d looks Tracker3D up by
    name each time it builds one (at start, after the camB delay locks, on r), so every tracker it makes sends."""
    check_track3d_args(argv)
    mod = load_track3d()
    mod.Tracker3D = sending_tracker(mod.Tracker3D, on_point)
    sys.argv = ["track3d.py"] + list(argv)
    mod.main()


# ---- command line ---------------------------------------------------------------------------------------------------

def control_config(path):
    """The ControlConfig in `path`: a RunConfig file (what `bouncer live --config` takes; its "control" part) or a bare
    ControlConfig. None: the defaults."""
    if path is None:
        return ControlConfig()
    d = json.loads(Path(path).read_text())
    return RunConfig.from_dict(d).control if "control" in d else load_config(ControlConfig, path)


def main(argv=None):
    # allow_abbrev off everywhere: an option meant for track3d must never be prefix-matched to one of ours
    common = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    common.add_argument("--host", default="127.0.0.1", help="the control process's address (default 127.0.0.1)")
    common.add_argument("--port", type=int, default=PORT, help=f"the control process's UDP port (default {PORT})")
    tf = common.add_mutually_exclusive_group()
    tf.add_argument("--transform", help="tracker-to-base transform JSON (bouncer/vision/transform.py, bouncer/tools/fit_transform.py)")
    tf.add_argument("--shift", nargs=3, type=float, metavar=("TX", "TY", "TZ"),
                    help="no transform file: the tracker point (m) that lands on the nominal face centre, axes kept "
                         "(default 0 0 0, the board centre)")
    common.add_argument("--config", help="the control process's config.json (a RunConfig, or a bare ControlConfig), "
                                         "for face_nominal")
    common.add_argument("--stamp-latency-ms", type=float, default=0.0,
                        help="measured glass-to-stamp latency, taken off every capture stamp")
    common.add_argument("--volume-half-xy", type=float, default=BounceVolume.half_xy,
                        help="bounce volume: half width in base x and y around the face centre, m")
    common.add_argument("--volume-below", type=float, default=BounceVolume.below,
                        help="bounce volume: depth below the nominal face height, m")
    common.add_argument("--volume-above", type=float, default=BounceVolume.above,
                        help="bounce volume: height above the nominal face height, m")

    ap = argparse.ArgumentParser(prog="bouncer send", description=__doc__.split("\n\n")[0], allow_abbrev=False)
    sub = ap.add_subparsers(dest="source", required=True)
    rp = sub.add_parser("replay", parents=[common], allow_abbrev=False, help="a recorded take, in real time")
    rp.add_argument("take", help="runs/<track3d take> (its track.csv)")
    rp.add_argument("--delay-ms", type=float, default=12.0, help="send each point this long after its stamp")
    rp.add_argument("--repeat", type=int, default=1, help="play the take this many times, 1 s apart")
    sub.add_parser("live", parents=[common], allow_abbrev=False,
                   help="the live tracker (spike/track3d.py); options not listed here go to track3d")
    a, rest = ap.parse_known_args(argv)
    if a.source == "replay":
        if rest:
            ap.error(f"replay takes one take folder and no track3d options (got {rest})")
        if a.delay_ms < 0 or a.repeat < 1:
            ap.error("--delay-ms must be >= 0 and --repeat >= 1")
    else:
        check_track3d_args(rest)
    if a.stamp_latency_ms < 0:
        ap.error("--stamp-latency-ms must be >= 0 (a negative one would stamp points in the future)")

    cfg = control_config(a.config)
    face = np.asarray(cfg.face_nominal, float)
    if a.transform:
        transform = RigidTransform.load(a.transform)
    else:
        transform = RigidTransform.from_shift(a.shift if a.shift else (0.0, 0.0, 0.0), face)
    volume = BounceVolume(tuple(face), a.volume_half_xy, a.volume_below, a.volume_above)
    sender = BallSender(host=a.host, port=a.port)
    vision = VisionSender(transform, volume, sender, a.stamp_latency_ms / 1000)
    rms = "" if transform.rms_m is None or "rms" in transform.source else f", rms {transform.rms_m * 1000:.1f} mm"
    _say(f"send: {a.source} -> {a.host}:{a.port}; transform {a.transform or '(no file)'}: "
         f"{transform.source}{rms}; volume +/-{volume.half_xy:.2f} m sideways, {volume.below:.2f} m below to "
         f"{volume.above:.2f} m above the face centre {np.round(face, 3).tolist()}; "
         f"stamp latency {a.stamp_latency_ms:.1f} ms")
    try:
        if a.source == "live":
            live(rest, vision.on_point)
        else:
            replay(a.take, vision.on_point, a.delay_ms / 1000, a.repeat)
    except KeyboardInterrupt:
        pass
    finally:
        age = vision.age_ms()
        _say(f"send: sent {vision.sent}, rejected {vision.rejected} (outside the bounce volume), "
             f"socket errors {sender.errors}" + ("" if age is None else
                                                 f"; age at send ms p50 {age['p50']:.1f} p99 {age['p99']:.1f} "
                                                 f"max {age['max']:.1f}"))
        sender.close()
    return vision


if __name__ == "__main__":
    main()
