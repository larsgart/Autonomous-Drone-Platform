"""The control loop's pace, and what may not interrupt it."""

import gc
import logging
import os
import sys
import threading
import time

import pytest

from models import config, realtime
from models.flight_controller import Phase
from tests.harness import Flight, hovering


class Stop(Exception):
    pass


def run_loop(monkeypatch, step_times, on_step=lambda f: None):
    """Run fc.run() on a fake clock; tick i takes step_times[i]. Returns the sleeps."""
    f = Flight()
    sleeps, times = [], iter(step_times)

    def step():
        on_step(f)
        duration = next(times, None)
        if duration is None:
            raise Stop
        f.clock.t += duration

    def sleep(seconds):
        sleeps.append(seconds)
        f.clock.t += seconds

    f.fc.step = step
    monkeypatch.setattr("models.flight_controller.time.sleep", sleep)
    with pytest.raises(Stop):
        f.fc.run()
    return sleeps


def test_loop_keeps_the_rate(monkeypatch):
    assert run_loop(monkeypatch, [0.001, 0.003, 0.002]) == pytest.approx([0.004, 0.002, 0.003])


def test_a_loop_that_is_always_late_still_pauses_in_every_tick(monkeypatch):
    """With real-time priority it would otherwise starve the pose thread."""
    sleeps = run_loop(monkeypatch, [0.02] * 50)
    assert len(sleeps) == 50 and min(sleeps) == config.LOOP_MIN_PAUSE_S


def test_overrun_warnings_are_limited_and_none_is_lost(monkeypatch, caplog):
    run_loop(monkeypatch, [0.02] * 100 + [0.05] + [0.001] * 300)
    messages = [r.message for r in caplog.records if "overrun" in r.message]
    assert 2 <= len(messages) <= 4
    assert sum(int(m.split("overrun ")[1].split()[0]) for m in messages) == 101
    assert "by up to 45." in messages[-1]


def test_no_garbage_collection_or_slow_gil_while_the_loop_runs(monkeypatch):
    before = sys.getswitchinterval()
    seen = []
    run_loop(monkeypatch, [0.001] * 3, lambda f: seen.append((gc.isenabled(), sys.getswitchinterval())))
    assert len(seen) == 4 and all(
        not on and interval == pytest.approx(config.GIL_SWITCH_INTERVAL_S) for on, interval in seen)
    assert gc.isenabled() and gc.get_freeze_count() == 0
    assert sys.getswitchinterval() == pytest.approx(before)


@pytest.mark.parametrize("disarmed,pending,collects", [
    (True, 10, False), (True, config.GC_PENDING_DISARMED + 1, True),
    (False, config.GC_PENDING_DISARMED + 1, False), (False, config.GC_PENDING_ARMED + 1, True)])
def test_garbage_is_collected_on_the_ground_and_in_flight_only_to_bound_memory(monkeypatch, disarmed, pending, collects):
    calls = []
    monkeypatch.setattr(realtime.gc, "get_count", lambda: (pending, 0, 0))
    monkeypatch.setattr(realtime.gc, "collect", lambda: calls.append(1))
    realtime.collect_garbage(disarmed)
    assert bool(calls) == collects


def test_flying_hardly_produces_garbage():
    """So collection in flight stays a backstop: hours away at this rate."""
    f = hovering()
    gc.collect()
    gc.disable()
    try:
        before, ticks = gc.get_count()[0], 600
        f.run(ticks * f.period)
        assert f.fc.phase is Phase.FLYING
        per_tick = (gc.get_count()[0] - before) / ticks
    finally:
        gc.enable()
    assert config.GC_PENDING_ARMED / max(per_tick, 1e-9) * f.period > 1800


def test_priority_is_asked_for_this_thread_only_and_given_back(monkeypatch):
    calls = []
    monkeypatch.setattr(os, "sched_setscheduler", lambda pid, policy, param: calls.append(
        (pid, policy, param.sched_priority, threading.get_ident())))
    with realtime.realtime_loop():
        pass
    me = threading.get_ident()
    assert calls == [(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, config.REALTIME_PRIORITY, me),
                     (0, os.SCHED_OTHER | os.SCHED_RESET_ON_FORK, 0, me)]


def test_missing_permission_only_warns(monkeypatch, caplog):
    def refuse(*args):
        raise PermissionError(1, "Operation not permitted")

    monkeypatch.setattr(os, "sched_setscheduler", refuse)
    with caplog.at_level(logging.WARNING), realtime.realtime_loop():
        pass
    assert caplog.text.count("No real-time priority") == 1


def test_a_busy_thread_cannot_hold_up_the_loop_for_a_tick():
    """Measured on this machine: about 5 ms with Python's default interval."""
    done = threading.Event()

    def hog():
        while not done.is_set():
            sum(range(1000))

    threading.Thread(target=hog, daemon=True).start()
    waits = []
    try:
        with realtime.realtime_loop():
            for _ in range(100):
                start = time.monotonic()
                time.sleep(0.001)
                waits.append(time.monotonic() - start - 0.001)
    finally:
        done.set()
    assert sorted(waits)[50] < 0.003
