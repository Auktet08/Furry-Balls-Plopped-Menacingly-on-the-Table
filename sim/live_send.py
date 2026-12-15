"""Send the tracker's 3D ball points to the live runner (sim/live.py) over local UDP.

    .venv/bin/python -m sim.live_send replay runs/<track3d take> [--delay-ms 12] [--repeat 3]
    .venv-calib/bin/python -m sim.live_send live [spike/track3d.py's own options, e.g. --label drop]

One JSON datagram per accepted 3D point, {"type": "ball", "seq": n, "t": stamp, "p": [x, y, z]}: desk frame (m),
stamped on time.perf_counter's clock. That clock is shared by the processes on one machine (mach_absolute_time on
macOS, QueryPerformanceCounter on Windows), so the runner compares stamps with its own clock directly.

replay  a recorded take's accepted points, re-stamped onto the current clock and each sent `--delay-ms` after its
        stamp comes due (default 12 ms: the live tracker waits one to two frames for camB before it pairs a point).
        Between repeats it pauses 1 s, so the runner sees the track go stale and starts a new episode.
live    spike/track3d.py's live mode, unchanged: its window and keys work as usual. Its Tracker3D is swapped for a
        subclass that also sends every accepted point. Stamps are track3d's (taken when a frame is decoded, so late
        by the camera's glass-to-decode latency; the runner's --stamp-latency-ms takes that off).

Only the standard library and numpy, so it runs in either venv (.venv-calib has the camera stack).
"""

import argparse
import importlib.util
import json
import socket
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
PORT = 5006                 # spike/sim_follow.py listens on 5005


class Sender:
    def __init__(self, host="127.0.0.1", port=PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest = (host, port)
        self.seq = 0
        self.errors = 0

    def send(self, t, p):
        """Never raises: a socket error (no runner listening) is counted, so it can't stop the tracker."""
        try:
            self.sock.sendto(encode(self.seq, t, p), self.dest)
        except OSError:
            self.errors += 1
        self.seq += 1


def encode(seq, t, p):
    return json.dumps({"type": "ball", "seq": seq, "t": float(t), "p": [float(x) for x in p]}).encode()


def decode(data):
    """-> (seq, stamp, p) or None for anything that isn't a ball point."""
    try:
        m = json.loads(data)
    except ValueError:
        return None
    if not isinstance(m, dict) or m.get("type") != "ball":
        return None
    return m["seq"], float(m["t"]), np.asarray(m["p"], float)


def take_points(take):
    """A take's accepted points (track.csv rows with ok = 1; older takes have no ok column): T, P."""
    d = np.genfromtxt(Path(take) / "track.csv", delimiter=",", names=True)
    if "ok" in d.dtype.names:
        d = d[d["ok"] == 1]
    return d["t"], np.stack([d["x"], d["y"], d["z"]], 1)


def replay(take, send, delay=0.012, repeat=1, clock=time.perf_counter, sleep=time.sleep, lead=0.5, pause=1.0):
    """Send a take's points in real time: stamp = the point's time on the current clock, sent `delay` s later."""
    T, P = take_points(take)
    for r in range(repeat):
        t0 = clock() + lead
        for t, p in zip(T, P):
            stamp = t0 + (t - T[0])
            wait = stamp + delay - clock()
            if wait > 0:
                sleep(wait)
            send(stamp, p)
        if r + 1 < repeat:
            sleep(pause)
    return len(T) * repeat


def sending_tracker(base, send):
    """track3d's Tracker3D, also sending every accepted point."""
    class Sending(base):
        def add(self, cam, t, uv):
            new = super().add(cam, t, uv)
            for q in new:
                if q["ok"]:
                    send(q["t"], q["p"])
            return new
    return Sending


def live(argv, send):
    sys.dont_write_bytecode = True        # spike/ stays untouched (no new __pycache__ files)
    spec = importlib.util.spec_from_file_location("track3d", ROOT / "spike/track3d.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.Tracker3D = sending_tracker(mod.Tracker3D, send)
    sys.argv = ["track3d.py"] + argv
    mod.main()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("source", choices=("replay", "live"))
    ap.add_argument("take", nargs="?", help="replay: runs/<track3d take>")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--delay-ms", type=float, default=12.0, help="replay: send each point this long after its stamp")
    ap.add_argument("--repeat", type=int, default=1, help="replay: play the take this many times")
    a, rest = ap.parse_known_args()
    sender = Sender(port=a.port)
    if a.source == "live":
        live(rest, sender.send)
        return
    if rest or not a.take:
        ap.error("replay takes one take folder and no track3d options")
    n = replay(a.take, sender.send, a.delay_ms / 1000, a.repeat)
    print(f"sent {n} points to 127.0.0.1:{a.port}")


if __name__ == "__main__":
    main()
