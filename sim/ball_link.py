"""The wire between the two processes: one UDP datagram per ball point, fire and forget, on the local machine.

    vision process (sim/live_send.py) --BallSender--> 127.0.0.1:PORT --UdpBallSource--> control process (sim/live.py)

Packet (little-endian, 40 bytes):  magic b"BL", version (u16), seq (u32), t_cap (f64), x, y, z (f64)
    t_cap   capture time on time.perf_counter's clock. Both processes run on one machine (both in WSL2 on the lab
            laptop), and perf_counter is the machine's monotonic clock, so the control process compares it with its
            own clock directly.
    x, y, z ball centre in the robot base frame, m (the vision process applies the tracker-to-base transform).
    seq     counts every point the sender sent, so the receiver can count losses.

A ball source is anything with drain(t_now) -> list of BallPoint: every point available by t_now, in arrival order.
UdpBallSource is the real one; sim/camera.py's SimCamera is the simulated one.
"""

import socket
import struct
from typing import NamedTuple

import numpy as np

PORT = 5006
MAGIC = b"BL"
VERSION = 1
_PACKET = struct.Struct("<2sHIdddd")


class BallPoint(NamedTuple):
    t_cap: float                      # capture time, control clock, s
    p: np.ndarray                     # ball centre, base frame, m


def encode(seq, t_cap, p):
    return _PACKET.pack(MAGIC, VERSION, seq & 0xFFFFFFFF, float(t_cap), float(p[0]), float(p[1]), float(p[2]))


def decode(data):
    """-> (seq, BallPoint), or None for anything that isn't a ball packet of this version."""
    if len(data) != _PACKET.size:
        return None
    magic, version, seq, t, x, y, z = _PACKET.unpack(data)
    if magic != MAGIC or version != VERSION:
        return None
    return seq, BallPoint(t, np.array([x, y, z]))


class BallSender:
    """Sends ball points. Never raises on a socket error (no receiver listening): it counts it, so it can never stop
    the tracker."""

    def __init__(self, host="127.0.0.1", port=PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest = (host, port)
        self.seq = 0
        self.errors = 0

    def send(self, t_cap, p_base):
        try:
            self.sock.sendto(encode(self.seq, t_cap, p_base), self.dest)
        except OSError:
            self.errors += 1
        self.seq += 1

    def close(self):
        self.sock.close()


class UdpBallSource:
    """Non-blocking receiver. drain() returns every queued point; t_now is unused (UDP points are available as soon
    as they arrive)."""

    def __init__(self, port=PORT, host="127.0.0.1"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.last_seq = None
        self.received = 0
        self.lost = 0

    def drain(self, t_now=None):
        points = []
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                return points
            msg = decode(data)
            if msg is None:
                continue
            seq, point = msg
            if self.last_seq is not None and seq > self.last_seq + 1:
                self.lost += seq - self.last_seq - 1
            self.last_seq = seq
            self.received += 1
            points.append(point)

    def close(self):
        self.sock.close()
