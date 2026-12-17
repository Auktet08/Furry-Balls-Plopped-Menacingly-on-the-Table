"""The wire between the two processes: one UDP datagram per ball point, fire and forget.

    vision process (bouncer/bounce/sender.py)
        --BallSender--> host:PORT --UdpBallSource-->
    control process (bouncer/bounce/control/loop.py)

Packet, version 2 (little-endian, 48 bytes):  magic b"BL", version (u16), seq (u32), t_cap, t_send, x, y, z (f64)
    t_cap   capture time on the SENDER's time.perf_counter clock, s
    t_send  when the sender sent this packet, on the same clock, s
    x, y, z ball centre in the robot base frame, m (the vision process applies the tracker-to-base transform)
    seq     counts every point the sender sent, so the receiver can count losses

The two processes don't have to share a clock. The cameras run on native Windows, and the control process may run
there too (one perf_counter clock: QueryPerformanceCounter) or inside WSL2 (CLOCK_MONOTONIC of the Linux VM, a
different epoch). The receiver moves every capture stamp onto its own clock: each packet's (arrival - t_send) is the
offset between the clocks plus that packet's transit and its wait in the socket buffer, never less than the offset,
so the smallest recent one is the offset (ClockOffset; on one machine it comes out at the loopback transit, tens of
microseconds). Version 1 packets (no t_send) are refused and counted, so a stale sender can't feed stamps from a
clock the receiver can't map.

A ball source is anything with drain(t_now) -> list of BallPoint: every point available by t_now, in arrival order,
stamped on the receiver's clock. UdpBallSource is the real one; bouncer/bounce/sim/camera.py's SimCamera is the
simulated one.
"""

import math
import socket
import struct
import time
from typing import NamedTuple

import numpy as np

PORT = 5006
MAGIC = b"BL"
VERSION = 2
_PACKET = struct.Struct("<2sHIddddd")
_HEADER = struct.Struct("<2sH")
MAX_AGE_S = 0.5                       # a point older than this on arrival is dropped (the stale-track watchdog
                                      # ends an episode after 0.25 s without points: older ones can't help)


class BallPoint(NamedTuple):
    t_cap: float                      # capture time, control clock, s
    p: np.ndarray                     # ball centre, base frame, m


class Packet(NamedTuple):
    seq: int
    t_cap: float                      # sender's clock, s
    t_send: float                     # sender's clock, s
    p: np.ndarray                     # base frame, m


def encode(seq, t_cap, t_send, p):
    return _PACKET.pack(MAGIC, VERSION, seq & 0xFFFFFFFF, float(t_cap), float(t_send),
                        float(p[0]), float(p[1]), float(p[2]))


def decode(data):
    """-> Packet, or None for anything that isn't a ball packet of this version."""
    if len(data) != _PACKET.size:
        return None
    magic, version, seq, t_cap, t_send, x, y, z = _PACKET.unpack(data)
    if magic != MAGIC or version != VERSION:
        return None
    return Packet(seq, t_cap, t_send, np.array([x, y, z]))


def packet_version(data):
    """The version field of anything that starts with the magic, else None (to tell an old sender from noise)."""
    if len(data) < _HEADER.size:
        return None
    magic, version = _HEADER.unpack_from(data)
    return version if magic == MAGIC else None


class ClockOffset:
    """offset such that (sender's clock) + offset = (receiver's clock), from (t_send, t_recv) samples.

    Each sample t_recv - t_send is the offset plus that packet's transit and its wait in the receive buffer, so the
    smallest recent sample is the best estimate. A running minimum over the current and the previous block of
    `block` samples (~2.5-5 s at 120 points/s) follows slow drift; a restarted sender calls reset()."""

    def __init__(self, block=300):
        self.block = block
        self.reset()

    def reset(self):
        self._prev = self._cur = math.inf
        self._n = 0

    def update(self, t_send, t_recv):
        sample = t_recv - t_send
        if sample < self._cur:
            self._cur = sample
        self._n += 1
        if self._n >= self.block:
            self._prev, self._cur, self._n = self._cur, math.inf, 0

    @property
    def offset(self):
        """s; inf before the first sample."""
        return min(self._prev, self._cur)


class BallSender:
    """Sends ball points. Never raises on a socket error (no receiver listening): it counts it, so it can never stop
    the tracker."""

    def __init__(self, host="127.0.0.1", port=PORT, clock=time.perf_counter):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest = (host, port)
        self.clock = clock
        self.seq = 0
        self.errors = 0

    def send(self, t_cap, p_base):
        """t_cap on this process's clock. -> the send time stamped into the packet."""
        t_send = self.clock()
        try:
            self.sock.sendto(encode(self.seq, t_cap, t_send, p_base), self.dest)
        except OSError:
            self.errors += 1
        self.seq += 1
        return t_send

    def close(self):
        self.sock.close()


class UdpBallSource:
    """Non-blocking receiver. drain() returns every queued point, its stamp moved onto this process's clock; t_now is
    unused (UDP points are available as soon as they arrive).

    Counters: received (points handed out), lost (gaps in seq), stale (older than max_age_s on arrival, dropped),
    refused (ball packets of another version), restarts (seq went backwards: a new sender, whose clock offset is
    measured afresh), discarded (dropped by discard_pending)."""

    def __init__(self, port=PORT, host="127.0.0.1", clock=time.perf_counter, max_age_s=MAX_AGE_S):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.clock = clock
        self.max_age_s = max_age_s
        self.offset = ClockOffset()
        self.last_seq = None
        self.received = self.lost = self.stale = self.refused = self.restarts = self.discarded = 0

    def _read(self):
        """[(Packet, arrival time on our clock)] for everything queued now."""
        got = []
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except (BlockingIOError, InterruptedError):
                return got
            except ConnectionResetError:  # Windows: an ICMP "port unreachable" from an earlier send; not data
                continue
            t_recv = self.clock()
            msg = decode(data)
            if msg is None:
                if packet_version(data) not in (None, VERSION):
                    self.refused += 1
                continue
            got.append((msg, t_recv))

    def _sequence(self, seq):
        if self.last_seq is not None:
            if seq > self.last_seq + 1:
                self.lost += seq - self.last_seq - 1
            elif seq <= self.last_seq:  # the sender restarted (its count began again): its clock may be another
                self.restarts += 1
                self.offset.reset()
        self.last_seq = seq

    def drain(self, t_now=None):
        got = self._read()
        for msg, t_recv in got:      # update the offset with the whole batch first, so a batch maps consistently
            self._sequence(msg.seq)
            self.offset.update(msg.t_send, t_recv)
        points = []
        offset = self.offset.offset
        for msg, t_recv in got:
            t_cap = msg.t_cap + offset
            if t_recv - t_cap > self.max_age_s:
                self.stale += 1
                continue
            self.received += 1
            points.append(BallPoint(t_cap, msg.p))
        return points

    def discard_pending(self):
        """Drop everything queued so far (the points that piled up while the arm made its start move), keeping the
        sequence count in step so they don't show up as losses. -> how many were dropped."""
        got = self._read()
        for msg, _ in got:
            self._sequence(msg.seq)
        self.discarded += len(got)
        return len(got)

    def stats(self):
        off = self.offset.offset
        return {"points_received": self.received, "points_lost": self.lost, "points_stale": self.stale,
                "packets_refused": self.refused, "sender_restarts": self.restarts,
                "points_discarded_at_start": self.discarded,
                "clock_offset_s": None if math.isinf(off) else off}

    def close(self):
        self.sock.close()
