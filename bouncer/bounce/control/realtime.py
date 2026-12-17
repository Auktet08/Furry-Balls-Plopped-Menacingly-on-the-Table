"""Timing for the real-time control loop: the wall clock, and raising the process's scheduling priority.

A clock has two methods, so the same loop runs in real time (RealClock) and in simulation (world.SimClock, whose
wait_until steps the physics instead of sleeping):

    now() -> s
    wait_until(t_due) -> the time it actually returned at (>= t_due)
"""

import os
import sys
import time

SPIN_S = 0.0005        # sleep until this long before a tick is due, then spin: sleep() alone overshoots by ~0.1-1 ms


class RealClock:
    """time.perf_counter: this process's monotonic clock. Ball points arrive already moved onto it
    (bouncer/bounce/ball_link.py maps the vision process's stamps, whichever clock they came from)."""

    def __init__(self, clock=time.perf_counter, sleep=time.sleep):
        self._clock, self._sleep = clock, sleep

    def now(self):
        return self._clock()

    def wait_until(self, t_due):
        while True:
            now = self._clock()
            left = t_due - now
            if left <= 0:
                return now
            if left > SPIN_S:
                self._sleep(left - SPIN_S)


def raise_process_priority():
    """Best effort: ask the OS to schedule this process ahead of ordinary ones. -> a line saying what happened.

    Linux (WSL2): SCHED_FIFO if allowed (root or CAP_SYS_NICE), else a lower nice value, else nothing.
    Windows: HIGH_PRIORITY_CLASS through the Win32 API.
    """
    if sys.platform.startswith("linux"):
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(10))
            return "SCHED_FIFO priority 10"
        except (PermissionError, OSError, AttributeError):
            pass
        try:
            os.nice(-10)
            return "nice -10"
        except (PermissionError, OSError):
            return "normal priority (no permission to raise it; run with sudo or grant CAP_SYS_NICE)"
    if sys.platform == "win32":
        try:
            import ctypes
            HIGH_PRIORITY_CLASS = 0x00000080
            handle = ctypes.windll.kernel32.GetCurrentProcess()
            if ctypes.windll.kernel32.SetPriorityClass(handle, HIGH_PRIORITY_CLASS):
                return "HIGH_PRIORITY_CLASS"
        except (OSError, AttributeError):
            pass
        return "normal priority (SetPriorityClass failed)"
    return f"normal priority (no priority code for {sys.platform})"
