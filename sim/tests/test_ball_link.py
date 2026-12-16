import json
import socket
import time

import numpy as np

from sim.ball_link import MAGIC, VERSION, BallSender, UdpBallSource, _PACKET, decode, encode


def test_round_trip_is_exact():
    p = np.array([0.0123456789, -0.40000001, 0.25e-3])
    seq, pt = decode(encode(7, 12345.678901234, p))
    assert seq == 7
    assert pt.t_cap == 12345.678901234                # f64 on the wire: stamps survive to the last bit
    assert np.array_equal(pt.p, p)
    assert len(encode(0, 0.0, p)) == 40


def test_seq_wraps_at_32_bits():
    seq, _ = decode(encode(2**32 + 5, 1.0, [0, 0, 0]))
    assert seq == 5


def test_foreign_and_malformed_packets_are_ignored():
    good = encode(1, 2.0, [0.1, 0.2, 0.3])
    assert decode(good[:-1]) is None                                    # short
    assert decode(good + b"\0") is None                                 # long
    assert decode(b"XX" + good[2:]) is None                             # wrong magic
    assert decode(_PACKET.pack(MAGIC, VERSION + 1, 1, 2.0, 0.1, 0.2, 0.3)) is None    # other version
    old = json.dumps({"type": "ball", "seq": 1, "t": 2.0, "p": [0.1, 0.2, 0.3]}).encode()  # the old JSON sender
    assert decode(old) is None
    assert decode(b"") is None


def drain_until(src, n, timeout=2.0):
    """Points from src until n have arrived (localhost UDP is near-instant, but not synchronous)."""
    points, t_end = [], time.monotonic() + timeout
    while len(points) < n and time.monotonic() < t_end:
        points += src.drain()
        time.sleep(0.001)
    return points


def test_localhost_link_counts_losses_and_skips_foreign_packets():
    src = UdpBallSource(port=0)                                         # ephemeral port
    port = src.sock.getsockname()[1]
    tx = BallSender(port=port)
    other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        tx.send(1.0, [0.0, 0.4, 0.3])                                   # seq 0
        tx.send(1.1, [0.0, 0.4, 0.31])                                  # seq 1
        tx.seq += 3                                                     # seq 2, 3, 4 "lost"
        other.sendto(b"not a ball packet", ("127.0.0.1", port))
        tx.send(1.2, [0.0, 0.4, 0.32])                                  # seq 5
        points = drain_until(src, 3)
        points += drain_until(src, 1, timeout=0.05)                     # the foreign packet must not show up
        assert [p.t_cap for p in points] == [1.0, 1.1, 1.2]
        assert np.allclose(points[2].p, [0.0, 0.4, 0.32])
        assert src.received == 3
        assert src.lost == 3
        assert src.last_seq == 5
        assert tx.errors == 0
    finally:
        tx.close()
        other.close()
        src.close()


def test_sender_never_raises_on_a_socket_error():
    tx = BallSender(port=9)
    tx.sock.close()                                                     # any send now fails with OSError
    tx.send(1.0, [0, 0, 0])
    tx.send(1.1, [0, 0, 0])
    assert tx.errors == 2
    assert tx.seq == 2                                                  # still counted, so the receiver sees a gap
