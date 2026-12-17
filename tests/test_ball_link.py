import json
import math
import socket
import struct
import time

import numpy as np
import pytest

from bouncer.bounce.ball_link import (
    _PACKET,
    MAGIC,
    VERSION,
    BallSender,
    ClockOffset,
    UdpBallSource,
    decode,
    encode,
    packet_version,
)


def test_round_trip_is_exact():
    p = np.array([0.0123456789, -0.40000001, 0.25e-3])
    pkt = decode(encode(7, 12345.678901234, 12345.690000001, p))
    assert pkt.seq == 7
    assert pkt.t_cap == 12345.678901234               # f64 on the wire: stamps survive to the last bit
    assert pkt.t_send == 12345.690000001
    assert np.array_equal(pkt.p, p)
    assert len(encode(0, 0.0, 0.0, p)) == 48


def test_seq_wraps_at_32_bits():
    assert decode(encode(2**32 + 5, 1.0, 1.0, [0, 0, 0])).seq == 5


def test_foreign_and_malformed_packets_are_ignored():
    good = encode(1, 2.0, 2.01, [0.1, 0.2, 0.3])
    assert decode(good[:-1]) is None                                    # short
    assert decode(good + b"\0") is None                                 # long
    assert decode(b"XX" + good[2:]) is None                             # wrong magic
    assert decode(_PACKET.pack(MAGIC, VERSION + 1, 1, 2.0, 2.0, 0.1, 0.2, 0.3)) is None   # other version
    old = json.dumps({"type": "ball", "seq": 1, "t": 2.0, "p": [0.1, 0.2, 0.3]}).encode()  # the old JSON sender
    assert decode(old) is None
    assert decode(b"") is None


def v1_packet(seq, t_cap, p):
    """What a sender from before version 2 sends: no send time, so its stamps can't be mapped."""
    return struct.pack("<2sHIdddd", MAGIC, 1, seq, t_cap, *p)


def test_packet_version_tells_an_old_sender_from_noise():
    assert packet_version(v1_packet(1, 2.0, [0, 0, 0])) == 1
    assert packet_version(encode(1, 2.0, 2.0, [0, 0, 0])) == VERSION
    assert packet_version(b"not a ball packet") is None
    assert packet_version(b"B") is None


# ---- the clock offset ------------------------------------------------------------------------------------------------

def test_clock_offset_is_the_smallest_recent_sample():
    off = ClockOffset(block=4)
    assert math.isinf(off.offset)
    for t_send, t_recv in [(10.0, 110.003), (10.1, 110.1002), (10.2, 110.2050)]:   # transits 3, 0.2, 5 ms
        off.update(t_send, t_recv)
    assert off.offset == pytest.approx(100.0002)


def test_clock_offset_forgets_old_samples_after_two_blocks():
    off = ClockOffset(block=2)
    off.update(0.0, 1.0)                              # offset 1.0 (a clock that later moves on, say)
    off.update(0.1, 1.2)
    for k in range(4):                                # two more blocks at offset 2.0
        off.update(1.0 + k, 3.0 + k)
    assert off.offset == pytest.approx(2.0)
    off.reset()
    assert math.isinf(off.offset)


# ---- over a real socket ----------------------------------------------------------------------------------------------

class Clock:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


def drain_until(src, n, timeout=2.0):
    """Points from src until n have arrived (localhost UDP is near-instant, but not synchronous)."""
    points, t_end = [], time.monotonic() + timeout
    while len(points) < n and time.monotonic() < t_end:
        points += src.drain()
        time.sleep(0.001)
    return points


@pytest.fixture
def link():
    """(sender clock, receiver clock, sender, receiver) on an ephemeral localhost port; the clocks are hand-set."""
    rx_clock, tx_clock = Clock(5000.0), Clock(0.0)
    src = UdpBallSource(port=0, clock=rx_clock)
    tx = BallSender(port=src.sock.getsockname()[1], clock=tx_clock)
    yield tx_clock, rx_clock, tx, src
    tx.close()
    src.close()


def test_stamps_move_onto_the_receivers_clock(link):
    """Sender and receiver clocks 4999.7 s apart (as Windows' QPC and WSL2's CLOCK_MONOTONIC can be): the stamps come
    out on the receiver's clock, the offset taken from the packet that waited least."""
    tx_clock, rx_clock, tx, src = link
    tx_clock.t = 0.30
    tx.send(0.25, [0.0, 0.4, 0.30])                   # sent at 0.30 on the sender's clock
    tx_clock.t = 0.31
    tx.send(0.26, [0.0, 0.4, 0.31])                   # sent at 0.31
    rx_clock.t = 5000.0105                            # drained 0.5 ms after the second was sent
    time.sleep(0.01)                                  # both queued, so one drain reads them together
    points = drain_until(src, 2)
    assert len(points) == 2
    offset = 5000.0105 - 0.31                         # the second packet's sample is the smaller one
    assert src.offset.offset == pytest.approx(offset)
    assert [p.t_cap for p in points] == pytest.approx([0.25 + offset, 0.26 + offset])   # the batch maps alike
    assert np.allclose(points[1].p, [0.0, 0.4, 0.31])
    assert src.stats()["clock_offset_s"] == pytest.approx(offset)


def test_old_points_are_dropped_and_counted(link):
    tx_clock, rx_clock, tx, src = link
    tx_clock.t, rx_clock.t = 1.0, 5001.0              # offset 5000 (transit 0)
    tx.send(0.40, [0, 0.4, 0.3])                      # 0.6 s old on arrival: dropped
    tx.send(0.70, [0, 0.4, 0.3])                      # 0.3 s old: kept
    points = drain_until(src, 1)
    points += drain_until(src, 1, timeout=0.05)
    assert [p.t_cap for p in points] == pytest.approx([5000.70])
    assert (src.received, src.stale) == (1, 1)


def test_losses_restarts_and_foreign_packets_are_counted(link):
    tx_clock, rx_clock, tx, src = link
    port = src.sock.getsockname()[1]
    other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        tx_clock.t, rx_clock.t = 1.0, 5001.0
        tx.send(0.99, [0.0, 0.4, 0.3])                # seq 0
        tx.seq += 3                                   # seq 1, 2, 3 "lost"
        tx.send(0.995, [0.0, 0.4, 0.3])               # seq 4
        other.sendto(b"not a ball packet", ("127.0.0.1", port))
        other.sendto(v1_packet(9, 0.99, [0, 0, 0]), ("127.0.0.1", port))
        points = drain_until(src, 2)
        points += drain_until(src, 1, timeout=0.05)   # neither foreign packet may show up
        assert len(points) == 2 and src.lost == 3 and src.refused == 1
        restarted = BallSender(port=port, clock=Clock(7.0))   # a new sender on another clock: seq starts again
        restarted.send(6.99, [0.0, 0.4, 0.3])
        rx_clock.t = 5002.0
        points = drain_until(src, 1)
        restarted.close()
        assert src.restarts == 1
        assert src.offset.offset == pytest.approx(5002.0 - 7.0)   # measured afresh, not the old 5000
        assert points[0].t_cap == pytest.approx(6.99 + 4995.0)
    finally:
        other.close()


def test_discard_pending_drops_the_backlog_without_counting_losses(link):
    tx_clock, rx_clock, tx, src = link
    tx_clock.t, rx_clock.t = 1.0, 5001.0
    for _ in range(5):
        tx.send(0.99, [0.0, 0.4, 0.3])
    deadline = time.monotonic() + 2.0
    dropped = 0
    while dropped < 5 and time.monotonic() < deadline:
        dropped += src.discard_pending()
        time.sleep(0.001)
    assert dropped == 5
    tx.send(0.995, [0.0, 0.4, 0.3])                   # seq 5 follows the discarded 0-4: no loss
    assert len(drain_until(src, 1)) == 1
    assert (src.lost, src.discarded, src.received) == (0, 5, 1)


def test_one_real_clock_maps_to_itself_within_the_transit():
    """Both ends on perf_counter (one process, as two processes on one Windows machine): the offset is the loopback
    transit and the buffer wait, well under a millisecond, and the stamps barely move."""
    src = UdpBallSource(port=0)
    tx = BallSender(port=src.sock.getsockname()[1])
    try:
        t_cap = time.perf_counter()
        tx.send(t_cap, [0, 0.4, 0.3])
        points = drain_until(src, 1)
        assert 0 <= src.offset.offset < 0.005
        assert points[0].t_cap - t_cap == pytest.approx(src.offset.offset)
    finally:
        tx.close()
        src.close()


def test_sender_never_raises_on_a_socket_error():
    tx = BallSender(port=9)
    tx.sock.close()                                                     # any send now fails with OSError
    tx.send(1.0, [0, 0, 0])
    tx.send(1.1, [0, 0, 0])
    assert tx.errors == 2
    assert tx.seq == 2                                                  # still counted, so the receiver sees a gap
