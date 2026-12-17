import time

import numpy as np
import pytest

import bouncer.vision.sender as sender_cli
from bouncer.ball_link import UdpBallSource
from bouncer.vision.transform import RigidTransform
from bouncer.config import ControlConfig
from bouncer.vision.sender import BounceVolume, VisionSender, replay, sending_tracker, take_points

FACE = np.array(ControlConfig().face_nominal)
RZ90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])     # tracker x -> base y, tracker y -> base -x


class FakeSender:
    def __init__(self, clock=None):
        self.sent, self.clock, self.errors = [], clock, 0

    def send(self, t_cap, p_base):
        self.sent.append((None if self.clock is None else self.clock(), t_cap, np.array(p_base)))


class FakeClock:
    """perf_counter and sleep for replay: sleeping moves time on, exactly."""
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t

    def sleep(self, dt):
        assert dt >= 0
        self.t += dt


def write_take(folder, rows, ok_column=True):
    """A track.csv in spike/track3d.py's format: rows of (t, x, y, z, ok)."""
    folder.mkdir(parents=True, exist_ok=True)
    head = "t,x,y,z,vx,vy,vz,reproj_px,ok,alias" if ok_column else "t,x,y,z,vx,vy,vz,reproj_px"
    lines = [head]
    for t, x, y, z, ok in rows:
        lines.append(f"{t:.6f},{x:.5f},{y:.5f},{z:.5f},nan,nan,nan,0.800" + (f",{ok},0" if ok_column else ""))
    (folder / "track.csv").write_text("\n".join(lines) + "\n")
    return folder


# ---- the bounce volume and the per-point path -----------------------------------------------------------------------

def test_volume_defaults_to_the_nominal_face_centre():
    assert np.allclose(BounceVolume().centre, FACE)


@pytest.mark.parametrize("d, inside", [
    ((0, 0, 0), True),
    ((0.29, -0.29, 0.99), True),
    ((0, 0, -0.149), True),
    ((0.31, 0, 0), False),
    ((0, -0.31, 0), False),
    ((0, 0, -0.16), False),                          # below the face
    ((0, 0, 1.01), False),                           # above the highest drop
    ((np.nan, 0, 0), False),
])
def test_volume_contains(d, inside):
    assert BounceVolume().contains(FACE + np.array(d)) is inside


def test_on_point_transforms_and_sends_with_the_stamp_latency_taken_off():
    T = RigidTransform(RZ90, FACE.copy())             # tracker origin on the face centre, turned 90 deg
    tx = FakeSender()
    vs = VisionSender(T, BounceVolume(), tx, stamp_latency=0.025, log=lambda s: None)
    assert vs.on_point(10.000, [0.10, 0.0, 0.20])
    (_, t_cap, p), = tx.sent
    assert t_cap == pytest.approx(9.975)
    assert np.allclose(p, FACE + [0.0, 0.10, 0.20])   # tracker +x is base +y
    assert (vs.sent, vs.rejected) == (1, 0)


def test_on_point_rejects_points_outside_the_volume():
    T = RigidTransform(RZ90, FACE.copy())
    tx, notes = FakeSender(), []
    vs = VisionSender(T, BounceVolume(), tx, log=notes.append)
    assert not vs.on_point(1.0, [0.0, 0.40, 0.0])     # tracker +y 0.4 m -> base -x 0.4 m: off to the side
    assert not vs.on_point(1.1, [0.0, 0.0, -0.5])     # under the face
    assert not vs.on_point(1.2, [np.nan, 0, 0])
    assert vs.on_point(1.3, [0.0, 0.0, 0.3])
    assert (vs.sent, vs.rejected) == (1, 3)
    assert [s[1] for s in tx.sent] == [1.3]
    assert len([n for n in notes if "outside" in n]) == 1        # rate limited: one note, not one per point


# ---- replay ---------------------------------------------------------------------------------------------------------

ROWS = [(50.000, 0.0, 0.0, 0.30, 1),
        (50.008, 0.0, 0.0, 0.29, 1),
        (50.017, 0.0, 0.0, 0.28, 0),                 # rejected by the tracker (reprojection): never played
        (50.025, 0.0, 0.0, 0.27, 1),
        (50.033, 0.0, 0.0, 0.26, 1)]


def test_take_points_keeps_ok_rows_and_reads_old_takes(tmp_path):
    T, P = take_points(write_take(tmp_path / "new", ROWS))
    assert np.allclose(T, [50.000, 50.008, 50.025, 50.033])
    assert np.allclose(P[:, 2], [0.30, 0.29, 0.27, 0.26])
    T, _ = take_points(write_take(tmp_path / "old", ROWS, ok_column=False))
    assert len(T) == 5
    T, P = take_points(write_take(tmp_path / "one", ROWS[:1]))           # a single row is still a list
    assert T.shape == (1,) and P.shape == (1, 3)
    with pytest.raises(ValueError, match="no accepted points"):
        take_points(write_take(tmp_path / "none", [ROWS[2]]))


def test_replay_restamps_onto_the_clock_and_sends_after_the_delay(tmp_path):
    take = write_take(tmp_path / "take", ROWS)
    clock = FakeClock(100.0)
    tx = FakeSender(clock)
    vs = VisionSender(RigidTransform.from_shift([0, 0, 0], FACE), BounceVolume(), tx, stamp_latency=0.004,
                      log=lambda s: None)
    n = replay(take, vs.on_point, delay=0.012, repeat=2, clock=clock, sleep=clock.sleep, lead=0.5, pause=1.0)
    assert n == 8 and vs.sent == 8
    offsets = np.array([0.0, 0.008, 0.025, 0.033])                       # the ok rows, from the first
    sent_at = np.array([s[0] for s in tx.sent])
    stamps = np.array([s[1] for s in tx.sent])
    first, second = slice(0, 4), slice(4, 8)
    # pass 1: the first point is captured `lead` from now; stamps keep the take's spacing, less the stamp latency
    assert np.allclose(stamps[first], 100.5 + offsets - 0.004)
    assert np.allclose(sent_at[first], 100.5 + offsets + 0.012)          # each handed over `delay` after capture
    # pass 2 starts after the pause, re-stamped on the clock again (not the take's 50 s stamps)
    t0 = sent_at[3] + 1.0 + 0.5
    assert np.allclose(stamps[second], t0 + offsets - 0.004)
    assert np.allclose(sent_at[second], t0 + offsets + 0.012)
    assert np.all(np.diff(stamps) > 0)                                   # in order
    assert np.allclose([s[2][2] for s in tx.sent[:4]], FACE[2] + np.array([0.30, 0.29, 0.27, 0.26]))


def test_replay_end_to_end_over_localhost(tmp_path):
    """main() replay -> BallSender -> a real UdpBallSource: the points arrive in the base frame, freshly stamped."""
    take = write_take(tmp_path / "take", ROWS)
    src = UdpBallSource(port=0)
    port = src.sock.getsockname()[1]
    try:
        t_start = time.perf_counter()
        vs = sender_cli.main(["replay", str(take), "--port", str(port), "--delay-ms", "0", "--shift", "0", "0", "0.1",
                             "--stamp-latency-ms", "5"])
        t_end = time.perf_counter()
        points, deadline = [], time.monotonic() + 2.0
        while len(points) < 4 and time.monotonic() < deadline:
            points += src.drain()
            time.sleep(0.001)
    finally:
        src.close()
    assert vs.sent == 4 and len(points) == 4 and src.lost == 0
    stamps = np.array([p.t_cap for p in points])
    assert np.all((stamps > t_start) & (stamps < t_end))
    assert np.allclose(np.diff(stamps), np.diff([50.000, 50.008, 50.025, 50.033]))
    # --shift 0 0 0.1: tracker (0, 0, 0.1) lands on the face centre, so tracker z 0.30 is 0.20 above it
    assert np.allclose(points[0].p, FACE + [0, 0, 0.20])


# ---- live -----------------------------------------------------------------------------------------------------------

def test_sending_tracker_passes_accepted_points_on_and_returns_all():
    class Tracker:                                    # stands in for spike/track3d.py's Tracker3D
        def __init__(self, out):
            self.out = out

        def add(self, cam, t, uv):
            return self.out

    out = [{"t": 1.0, "p": np.zeros(3), "ok": True}, {"t": 1.008, "p": np.ones(3), "ok": False},
           {"t": 1.017, "p": np.zeros(3), "ok": True}]
    got = []
    trk = sending_tracker(Tracker, lambda t, p: got.append(t))(out)
    assert trk.add(0, 1.02, (10.0, 20.0)) is out      # track3d still sees every point
    assert got == [1.0, 1.017]


def test_live_passes_unknown_options_to_track3d(monkeypatch):
    seen = {}
    monkeypatch.setattr(sender_cli, "live", lambda argv, on_point: seen.update(argv=argv, on_point=on_point))
    vs = sender_cli.main(["live", "--label", "drop", "--stamp-latency-ms", "20", "--b-delay-ms", "-2.0", "--video",
                         "--port", "5999", "--shift", "0.01", "0", "0"])
    assert seen["argv"] == ["--label", "drop", "--b-delay-ms", "-2.0", "--video"]
    assert vs.stamp_latency == pytest.approx(0.020)
    assert seen["on_point"] == vs.on_point
    assert np.allclose(vs.transform.apply([0.01, 0, 0]), FACE)


def test_live_refuses_track3d_replay():
    with pytest.raises(SystemExit, match="bouncer send replay"):
        sender_cli.live(["--replay", "runs/x"], lambda t, p: None)
    with pytest.raises(SystemExit):
        sender_cli.live(["--repl=runs/x"], lambda t, p: None)
