"""Process 1: the vision sender. Runs the stereo tracker (spike/track3d.py) at camera rate (~120 Hz), maps each
triangulated point into the robot base frame, drops outliers, and fires one UDP packet per point at the control
process (sim/ball_link.py). No control work here, no waiting on the receiver.

    .venv-calib/bin/python -m sim.live_send live --transform calib/tracker_to_base.json [track3d options]
    .venv/bin/python -m sim.live_send replay runs/<track3d take> --transform ... [--delay-ms 12] [--repeat 3]

    live    spike/track3d.py's live mode, unchanged: its window and keys work as usual. Its Tracker3D is swapped for
            a subclass that also sends every accepted point.
    replay  a recorded take's accepted points, re-stamped onto the current clock and each sent --delay-ms after its
            capture time (the live tracker waits one to two frames for camB before it pairs a point). Between repeats
            it pauses 1 s, so the control loop sees the track go stale and starts a new episode.

Pseudocode (the design notes):

    for each new triangulated point (t_cap, p_tracker):
        p_base = R @ p_tracker + t                      # tracker -> gravity-aligned base frame
        if in_bounce_volume(p_base):                    # basic outlier rejection before transmitting
            send(t_cap, p_base)

Capture times are track3d's (taken when a frame is decoded, so late by the camera's glass-to-decode latency;
--stamp-latency-ms takes a measured latency off every stamp).
"""

import argparse
from dataclasses import dataclass

import numpy as np

from sim.ball_link import PORT, BallSender
from sim.calibration import RigidTransform


@dataclass
class BounceVolume:
    """The box a real ball point must be in, around the nominal face centre (base frame): wide sideways, from a
    little below the face to well above the highest drop. Anything else is a misdetection."""
    centre: tuple = (0.0, 0.40, 0.25)
    half_xy: float = 0.30
    below: float = 0.15
    above: float = 1.00

    def contains(self, p):
        raise NotImplementedError


class VisionSender:
    """What the tracker calls for every accepted point."""

    def __init__(self, transform, volume, sender, stamp_latency=0.0):
        self.transform, self.volume, self.sender = transform, volume, sender
        self.stamp_latency = stamp_latency
        self.sent = self.rejected = 0

    def on_point(self, t_cap, p_tracker):
        """Transform, check the volume, send. -> True if sent."""
        raise NotImplementedError


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("source", choices=("replay", "live"))
    ap.add_argument("take", nargs="?", help="replay: runs/<track3d take>")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--transform", help="tracker-to-base transform JSON (sim/calibration.py)")
    raise NotImplementedError


if __name__ == "__main__":
    main()
