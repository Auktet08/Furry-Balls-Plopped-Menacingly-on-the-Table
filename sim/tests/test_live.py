"""ControlLoop with fake plug-ins: a scripted ball source, a recording backend and a manual clock. No MuJoCo, no
sockets: this checks the loop's own logic (episodes, watchdog, commitments, the fixed schedule, shutdown)."""

import gc

import numpy as np
import pytest

from sim.backend import ArmFeedback
from sim.ball_link import BallPoint
from sim.config import ControlConfig
from sim.guard import GuardFlag
from sim.live import ControlLoop

CFG = ControlConfig()
CFG.shaper.enabled = False            # the loop's own logic, poses as the controllers built them (the shaper is
                                      # tested on its own, and in the loop by test_the_shaper_sits_between_...)
DT = CFG.dt
G = CFG.g
CAMERA_DT = 1 / 120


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


def held_then_dropped(t_release, drop_height, t_end):
    """A ball held at drop_height above contact, released at t_release, free falling (no paddle) until t_end."""
    x, y, _ = CFG.face_nominal
    z0 = CFG.contact_height + drop_height
    pts = []
    for t in np.arange(0.0, t_end, CAMERA_DT):
        s = max(0.0, t - t_release)
        pts.append((float(t), [x, y, z0 - 0.5 * G * s * s]))
    return pts


def run_ticks(loop, t_end):
    for k in range(int(round(t_end / DT))):
        loop.tick(k * DT)


@pytest.fixture(autouse=True)
def restore_gc():
    yield
    gc.enable()


def test_no_points_eases_the_paddle_to_park_and_keeps_it_there():
    """From the nominal pose (where the backend's start move leaves the arm) down to the park pose, the mirror's start
    height, eased; then it stays."""
    backend = RecordingBackend()
    loop = ControlLoop(CFG, backend, ScriptedSource([]), ManualClock())
    run_ticks(loop, 0.5)
    assert not loop.episode_active and loop.episodes == 0
    assert loop.park_pose.z == pytest.approx(loop.mirror.z_start) and loop.park_pose.z < CFG.face_nominal[2]
    zs = np.array([p.z for p in backend.poses])
    assert zs[0] < CFG.face_nominal[2] and np.max(np.abs(np.diff(zs))) <= CFG.loop.park_speed * DT + 1e-12
    assert backend.poses[-1] == loop.park_pose


def test_a_drop_starts_an_episode_and_the_mirror_drives_the_height():
    backend = RecordingBackend()
    t_release, h = 0.5, 0.25
    loop = ControlLoop(CFG, backend, ScriptedSource(held_then_dropped(t_release, h, 0.5 + 0.2)), ManualClock())
    run_ticks(loop, 0.5 + 0.2)
    assert loop.episode_active and loop.episodes == 1
    assert not gc.isenabled()                                          # no collector while the ball is in play
    assert loop.predictor.predict_flight() is not None
    zs = np.array([p.z for p in backend.poses])
    assert zs[int(t_release / DT) - 1] == pytest.approx(loop.park_pose.z)          # parked while held
    assert backend.poses[-1].z == loop.mirror.z_cmd                    # the height sent is the mirror's
    # z = z_nom - alpha s b: below park while the ball is high, back up toward park as it nears contact
    assert zs.min() < CFG.face_nominal[2] - 0.001
    assert zs[-1] > zs.min()


def test_alpha_and_lateral_targets_are_committed_once_per_bounce():
    backend = RecordingBackend()
    loop = ControlLoop(CFG, backend, ScriptedSource(held_then_dropped(0.5, 0.25, 0.65)), ManualClock())
    calls = []
    loop.lateral.commit_at_apex = lambda *a: calls.append(a[0])
    run_ticks(loop, 0.65)
    assert calls == [0]                                                # flight 0's apex is its release, once
    assert loop.committed_bounce == 0


def caught_then_dropped_again(t_release, drop_height, t_catch, t_redrop, t_end):
    """Released at t_release, caught by hand at t_catch (held still where it was, in view the whole time), released
    again at t_redrop and free falling until t_end."""
    x, y, _ = CFG.face_nominal
    z0 = CFG.contact_height + drop_height
    z_caught = z0 - 0.5 * G * (t_catch - t_release) ** 2
    pts = []
    for t in np.arange(0.0, t_end, CAMERA_DT):
        if t < t_catch:
            s = max(0.0, t - t_release)
            z = z0 - 0.5 * G * s * s
        else:
            s = max(0.0, t - t_redrop)
            z = z_caught - 0.5 * G * s * s
        pts.append((float(t), [x, y, z]))
    return pts


def test_a_catch_and_re_drop_starts_a_fresh_rally():
    """The ball stays in view through a catch, so the episode never ends; the re-drop must still start over: the
    new bounce 0 is committed again, and nothing of the first rally (lateral state, the mirror's first-fall ease)
    carries over."""
    backend = RecordingBackend()
    t_catch, t_redrop, t_end = 0.6, 1.9, 2.0                           # caught before the first contact
    source = ScriptedSource(caught_then_dropped_again(0.5, 0.25, t_catch, t_redrop, t_end))
    loop = ControlLoop(CFG, backend, source, ManualClock())
    commits, orig_commit = [], loop.lateral.commit_at_apex

    def commit(idx, *rest):
        commits.append(idx)
        orig_commit(idx, *rest)
    loop.lateral.commit_at_apex = commit
    t_noticed = t_catch + 0.25                                         # (the refits lean toward the held points
    run_ticks(loop, t_noticed)                                         # for a while before the break shows)
    assert commits == [0] and not loop.predictor.in_flight             # first bounce 0 committed; then caught
    loop.lateral.drift_integral[:] = 0.05                              # stand-ins for a long first rally's state
    loop.lateral.xy_cmd = loop.lateral.xy_cmd + 0.03
    for k in range(int(round(t_noticed / DT)), int(round(t_end / DT))):
        loop.tick(k * DT)
    assert loop.episodes == 1 and loop.episode_active                  # one episode throughout
    assert loop.predictor.releases == 2
    assert commits == [0, 0]                                           # the new bounce 0 was committed too
    np.testing.assert_allclose(loop.lateral.drift_integral, 0.0)
    assert loop.mirror.first_fall_t0 is not None and loop.mirror.first_fall_t0 >= t_redrop


def test_stale_track_ends_the_episode_and_eases_back_to_park():
    backend = RecordingBackend()
    t_stop = 0.65                                                     # the camera loses the ball mid-fall
    loop = ControlLoop(CFG, backend, ScriptedSource(held_then_dropped(0.5, 0.25, t_stop)), ManualClock())
    run_ticks(loop, t_stop)
    in_fall = [p.z for p in backend.poses[int(0.5 / DT):]]
    run_ticks_from = int(round(t_stop / DT))
    for k in range(run_ticks_from, run_ticks_from + int(round(1.5 / DT))):
        loop.tick(k * DT)
    assert not loop.episode_active and gc.isenabled()
    assert loop.predictor.predict_flight() is None and loop.predictor.bounce_idx == 0
    assert loop.committed_bounce is None
    t_last_point = held_then_dropped(0.5, 0.25, t_stop)[-1][0]
    k_watchdog = int(np.ceil((t_last_point + CFG.loop.stale_track_s) / DT)) + 1   # first tick of the park ease
    after = [p.z for p in backend.poses[k_watchdog - 1:]]
    steps = np.abs(np.diff(after))
    assert steps.max() <= CFG.loop.park_speed * DT + 1e-9              # eased, never jumped
    assert after[-1] == pytest.approx(loop.park_pose.z)
    assert max(in_fall) > loop.park_pose.z + 0.001                     # the mirror did move it during the fall


def test_run_keeps_a_fixed_schedule_and_always_shuts_down():
    backend = RecordingBackend()
    loop = ControlLoop(CFG, backend, ScriptedSource([]), ManualClock(late=0.0003))
    result = loop.run(duration=0.1)
    assert result["ticks"] == 25 and backend.shutdowns == 1
    assert np.all(result["late_s"] < DT)                               # lateness does not pile up tick after tick


def test_run_shuts_the_arm_down_when_a_tick_raises():
    backend = RecordingBackend(fail_on_tick=3)
    loop = ControlLoop(CFG, backend, ScriptedSource([]), ManualClock())
    with pytest.raises(RuntimeError):
        loop.run(duration=1.0)
    assert backend.shutdowns == 1 and gc.isenabled()


def test_should_stop_ends_the_run():
    backend = RecordingBackend()
    loop = ControlLoop(CFG, backend, ScriptedSource([]), ManualClock())
    result = loop.run(should_stop=lambda t: t >= 10 * DT - 1e-9)
    assert result["ticks"] == 11                                       # ticks 0..10, stopping after tick 10


def test_a_stall_skips_the_missed_ticks_instead_of_replaying_them():
    class StallingClock(ManualClock):
        def wait_until(self, t_due):
            t = super().wait_until(t_due)
            if 0.04 <= t < 0.04 + DT / 2:               # one 30 ms stall at the 10th tick
                self.t += 0.030
            return self.t

    backend = RecordingBackend()
    loop = ControlLoop(CFG, backend, ScriptedSource([]), StallingClock())
    ticks_at = []
    result = loop.run(duration=0.1, on_tick=lambda k, t: ticks_at.append(t))
    assert result["skipped"] == 7                         # 30 ms late = 7 whole periods of 4 ms
    assert result["ticks"] + result["skipped"] == 25
    assert np.min(np.diff(ticks_at)) >= DT / 2            # never two ticks back to back


def test_the_shaper_sits_between_the_controllers_and_the_backend():
    cfg = ControlConfig()
    cfg.shaper.enabled = True
    backend = RecordingBackend()
    loop = ControlLoop(cfg, backend, ScriptedSource(held_then_dropped(0.5, 0.25, 0.7)), ManualClock())
    run_ticks(loop, 0.7)
    sent = np.array([p.z for p in backend.poses])
    acc = np.diff(sent, 2) / cfg.dt ** 2
    assert np.max(np.abs(acc)) <= cfg.shaper.acc_z + 1e-6               # what reaches the guard is shaped
    assert loop.pose_cmd.z == loop.mirror.z_cmd                         # what the controllers asked for is kept
