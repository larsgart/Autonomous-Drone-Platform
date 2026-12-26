"""
Keeping Python and Linux out of the control loop's way: garbage collection,
the GIL and scheduling.
"""

from __future__ import annotations

import gc
import logging
import os
import sys
from contextlib import contextmanager

from . import config

log = logging.getLogger(__name__)


@contextmanager
def realtime_loop():
    """For the thread that runs the control loop, while it runs.

    - No automatic garbage collection: it can strike in any tick. What exists
      by now is never scanned again; see collect_garbage() for the rest.
    - Threads that want the GIL get it sooner. With Python's default a busy
      pose thread can hold up the loop for a whole tick.
    - Real-time priority, if permitted. Linux applies it to the calling thread
      only, and RESET_ON_FORK keeps threads and processes started later at
      normal priority. The loop must therefore pause in every tick.
    """
    interval, collecting = sys.getswitchinterval(), gc.isenabled()
    gc.collect()
    gc.freeze()
    gc.disable()
    sys.setswitchinterval(config.GIL_SWITCH_INTERVAL_S)
    prioritised = _set_priority(os.SCHED_FIFO, config.REALTIME_PRIORITY)
    try:
        yield
    finally:
        if prioritised:
            _set_priority(os.SCHED_OTHER, 0)
        sys.setswitchinterval(interval)
        gc.unfreeze()
        if collecting:
            gc.enable()


def _set_priority(policy: int, priority: int) -> bool:
    try:
        os.sched_setscheduler(0, policy | os.SCHED_RESET_ON_FORK, os.sched_param(priority))
        return True
    except OSError as e:
        log.warning("No real-time priority for the control loop (%s): other programs can delay it. "
                    "README.md, Install, tells how to permit it", e)
        return False


def collect_garbage(disarmed: bool) -> None:
    """Only while disarmed, when a pause does no harm, or once so much has piled
    up that memory matters more. Most garbage never gets here: Python frees
    everything but reference cycles at once."""
    pending = gc.get_count()[0]
    if pending > (config.GC_PENDING_DISARMED if disarmed else config.GC_PENDING_ARMED):
        gc.collect()
        if not disarmed:
            log.warning("Garbage collected in flight: %d objects had piled up", pending)


class OverrunLog:
    """At most one warning per OVERRUN_LOG_PERIOD_S: logging every late tick
    would make the loop later still."""

    def __init__(self):
        self._count, self._worst = 0, 0.0
        self._next = float("-inf")

    def add(self, now: float, late_s: float) -> None:
        self._count += 1
        self._worst = max(self._worst, late_s)
        self.report(now)

    def report(self, now: float) -> None:
        if self._count and now >= self._next:
            log.warning("Control loop overrun %d times, by up to %.1f ms", self._count, self._worst * 1e3)
            self._count, self._worst = 0, 0.0
            self._next = now + config.OVERRUN_LOG_PERIOD_S
