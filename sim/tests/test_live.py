import numpy as np
import pytest

from sim.tests.arms import tuned
from sim.config import CameraConfig, RunConfig
from sim.live import LiveCamera, Runner, UdpSource, run, summarize
from sim.live_send import Sender, decode, encode, replay, sending_tracker
from sim.world import fly

FACE = np.array([0.0, 0.85, 0.30])
RATE = 120.0
DELAY = 0.012          # s from a point's stamp to when it is read (the tracker's pairing wait)


def drop_points(cfg, xy=(0.0, 0.0), h=0.25, hold=0.3, below=0.10, t0=0.2):
    """A ball held still h above the contact (desk frame, face point at the origin), then dropped and seen until
    it is `below` under the contact height: [(read time, stamp, p)], and the release time."""
    ph = cfg.physics
    z0 = ph.ball_r + h
    T, P = fly(ph, [xy[0], xy[1], z0], [0.0, 0.0, 0.0], 1.0)
    keep = P[:, 2] > ph.ball_r - below
    T, P = T[keep], P[keep]
    n_hold = int(hold * RATE)
    pts = [(t0 + i / RATE, np.array([xy[0], xy[1], z0])) for i in range(n_hold)]
    t_rel = t0 + n_hold / RATE
    for s in np.arange(0.0, T[-1], 1 / RATE):
        pts.append((t_rel + s, np.array([np.interp(s, T, P[:, k]) for k in range(3)])))
    return [(st + DELAY, st, p) for st, p in pts], t_rel


def drive(r, pts, t_end):
    """Tick the runner faster than real time; each point is read on the first tick at or after its read time."""
    k = i = 0
    while k * r.dt < t_end:
        t = k * r.dt
        new = []
        while i < len(pts) and pts[i][0] <= t:
            new.append((t, pts[i][1], pts[i][2]))
            i += 1
        r.tick(t, new)
        k += 1
    r.end_episode(k * r.dt, "run ended")
    return r.episodes()


def test_the_live_camera_shifts_desk_points_onto_the_face_and_hands_them_over_when_read():
    cam = LiveCamera(CameraConfig(), FACE, 9.81, np.random.default_rng(0), face_desk=[0.1, 0.2, 0.05])
    cam.push(0.010, 0.000, [0.1, 0.2, 0.07])
    cam.push(0.020, 0.008, [0.13, 0.2, 0.08])
    frames, _ = cam.poll(0.015)
    assert len(frames) == 1
    t_av, stamp, p = frames[0]
    assert (t_av, stamp) == (0.010, 0.000)
    assert np.allclose(p, FACE + [0.0, 0.0, 0.02])
    frames, _ = cam.poll(0.020)
    assert np.allclose(frames[0][2], FACE + [0.03, 0.0, 0.03])


def test_ghost_scores_a_real_drop_where_it_crosses_the_contact_height():
    cfg = tuned()
    r = Runner(cfg, "ghost", [0.0, 0.0, 0.0])
    pts, _ = drop_points(cfg)
    eps = drive(r, pts, 1.6)
    assert len(eps) == 1 and eps[0]["end"] == "track lost"      # the ball left the view, the track went stale
    (c,) = eps[0]["crossings"]
    assert c["z_contact_mm"] is None                             # no real contact: the ball fell past
    assert abs(c["dt_ms"]) < 3                                   # the sim paddle met an exactly stamped drop
    assert abs(c["pred_err_ms"]) < 3
    assert 0.9 < c["speed_ratio"] < 1.2
    assert c["xy_mm"] < 2
    assert eps[0]["predicted_contacts"] == 1


def test_handoff_bounces_the_sim_ball_on_from_the_real_drop_and_waits_for_the_track_to_go_stale():
    cfg = tuned()
    cfg.duration = 3.0
    r = Runner(cfg, "handoff", [0.0, 0.0, 0.0])
    pts, t_rel = drop_points(cfg)
    eps = drive(r, pts, 4.5)
    first = eps[0]
    assert first["outcome"] == "survived" and first["pass"]
    assert first["bounces"] >= 5
    h = first["handoff"]
    assert h["n_frames"] >= 6 and h["t"] > t_rel and h["v"][2] < 0
    assert r.n_ignored > 0                     # real points of the same drop, after the sim ball took over
    assert all("handoff" not in e for e in eps[1:])


def test_a_fall_out_of_the_paddles_reach_is_not_handed_off():
    cfg = tuned()
    r = Runner(cfg, "handoff", [0.0, 0.0, 0.0])
    pts, _ = drop_points(cfg, xy=(0.20, 0.0))
    eps = drive(r, pts, 1.6)
    assert [e for e in eps if "handoff" in e] == []
    assert eps[0]["end"] == "track lost"


class FakeClock:
    """Advances by `step` on every read and by the requested time on sleep: the loop runs faster than real time."""

    def __init__(self, t0=1000.0, step=2e-5):
        self.t, self.step = t0, step

    def __call__(self):
        self.t += self.step
        return self.t

    def sleep(self, s):
        self.t += s


class FakeSource:
    def __init__(self, clock, msgs):
        self.clock, self.msgs = clock, msgs        # (send time, seq, stamp, p), on the clock

    def drain(self):
        now = self.clock.t
        out = [(q, s, p) for t, q, s, p in self.msgs if t <= now]
        self.msgs = [m for m in self.msgs if m[0] > now]
        return out


def test_the_loop_keeps_the_tick_clock_and_reports_transport_delay_and_lost_points():
    cfg = tuned()
    r = Runner(cfg, "ghost", [0.0, 0.0, 0.0])
    clock = FakeClock()
    pts, _ = drop_points(cfg, t0=0.1)
    base = clock.t + 0.0
    msgs = [(base + t_read, q, base + stamp, p) for q, (t_read, stamp, p) in enumerate(pts) if q != 40]   # one lost
    stats = run(r, FakeSource(clock, msgs), 1.6, clock=clock, sleep=clock.sleep)
    assert stats["ticks"] == 800 and stats["seconds"] == pytest.approx(1.6)
    assert stats["points_read"] == len(pts) - 1 and stats["points_lost"] == 1
    assert DELAY * 1000 <= stats["transport_delay_ms"]["p50"] < DELAY * 1000 + 2.5    # read on the next tick
    assert stats["ticks_late_over_1ms"] == 0
    assert 0 <= r.t_last_point - pts[-1][0] < r.dt + 1e-3      # a point reaches the runner on the tick that reads it
    s = summarize(r, stats)
    assert s["episodes"] == 1 and s["ghost"]["all"]["crossings"] == 1
    assert r.tick_times.shape == (2, 800)


def test_points_cross_local_udp_unchanged_and_other_datagrams_are_dropped():
    src = UdpSource(port=0)
    port = src.sock.getsockname()[1]
    tx = Sender(port=port)
    tx.send(12.5, [0.1, -0.2, 0.3])
    tx.send(12.6, np.array([0.1, -0.2, 0.25]))
    tx.sock.sendto(b'{"type": "drop"}', ("127.0.0.1", port))
    tx.sock.sendto(b"not json", ("127.0.0.1", port))
    got = []
    for _ in range(200):
        got += src.drain()
        if len(got) == 2:
            break
    src.close()
    assert [(q, s) for q, s, _ in got] == [(0, 12.5), (1, 12.6)]
    assert np.allclose(got[1][2], [0.1, -0.2, 0.25])
    assert decode(encode(7, 1.0, [1, 2, 3]))[0] == 7


def test_replay_keeps_the_takes_spacing_and_sends_each_point_after_its_delay(tmp_path):
    rows = ["t,x,y,z,vx,vy,vz,reproj_px,ok,alias",
            "100.000,0,0,0.3,0,0,0,0.1,1,0",
            "100.008,0,0,0.29,0,0,0,0.1,1,0",
            "100.016,0,0,0.28,0,0,0,9.0,0,0",       # rejected point: not sent
            "100.025,0,0,0.27,0,0,0,0.1,1,0"]
    (tmp_path / "track.csv").write_text("\n".join(rows) + "\n")
    clock = FakeClock(t0=50.0, step=0.0)
    sent = []
    n = replay(tmp_path, lambda t, p: sent.append((clock.t, t, p[2])), delay=0.012, clock=clock,
               sleep=clock.sleep, lead=0.5)
    assert n == 3
    stamps = np.array([s for _, s, _ in sent])
    assert np.allclose(np.diff(stamps), [0.008, 0.017])
    assert stamps[0] == pytest.approx(50.5)
    assert np.allclose([w - s for w, s, _ in sent], 0.012)
    assert [z for _, _, z in sent] == [0.3, 0.29, 0.27]


def test_the_tracker_wrapper_sends_only_accepted_points_and_returns_them_all():
    class Base:
        def add(self, cam, t, uv):
            return [{"t": t, "p": np.array([0.0, 0.0, 0.1]), "ok": 1},
                    {"t": t + 0.001, "p": np.array([0.0, 0.0, 0.2]), "ok": 0}]
    sent = []
    trk = sending_tracker(Base, lambda t, p: sent.append((t, p[2])))()
    out = trk.add(0, 5.0, (1.0, 2.0))
    assert len(out) == 2 and sent == [(5.0, 0.1)]
