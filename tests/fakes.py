"""Fake plug-ins for the control loop's tests: a recording backend, a scripted ball source and a manual clock."""

import numpy as np

from bouncer.bounce.ball_link import BallPoint
from bouncer.robot.backend import ArmFeedback
from bouncer.robot.guard import GuardFlag


class RecordingBackend:
    def __init__(self, fail_on_tick=None):
        self.poses, self.shutdowns, self.fail_on_tick = [], 0, fail_on_tick

    def send_pose_guarded(self, pose, dt):
        if self.fail_on_tick is not None and len(self.poses) == self.fail_on_tick:
            raise RuntimeError("arm fault")
        self.poses.append(pose)
        return ArmFeedback(np.zeros(6), None, GuardFlag.OK, 0)

    def shutdown(self):
        self.shutdowns += 1


class ScriptedSource:
    """Hands out (t_cap, p) points once the loop's time passes t_cap."""

    def __init__(self, points):
        self.points = sorted(points, key=lambda tp: tp[0])
        self.i = 0

    def drain(self, t_now):
        out = []
        while self.i < len(self.points) and self.points[self.i][0] <= t_now:
            t, p = self.points[self.i]
            out.append(BallPoint(t, np.asarray(p, float)))
            self.i += 1
        return out


class ManualClock:
    """Time jumps straight to each due time, plus an optional fixed lateness."""

    def __init__(self, late=0.0):
        self.t, self.late = 0.0, late

    def now(self):
        return self.t

    def wait_until(self, t_due):
        self.t = max(self.t, t_due) + self.late
        return self.t
