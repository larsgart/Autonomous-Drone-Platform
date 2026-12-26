"""Telemetry from the control loop to the flight log, the live view and the page."""

import json
import socket
import urllib.request

import numpy as np
import pytest

from models import config
from models.estimator import attitude
from models.flight_controller import Phase
from models.telemetry import COLUMNS, PHASES, Telemetry, decode, start_recorder
from tests.harness import Flight
from tools import live_view
from tools.flight_data import PAGE_COLUMNS, load_log, log_recording, page_row, quaternion
from tools.viewer_page import render


class ListTelemetry:
    def __init__(self):
        self.ticks, self.events = [], []

    def record(self, tick):
        self.ticks.append(tick)

    def event(self, t, label):
        self.events.append(label)


def socket_pair():
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    theirs.setblocking(False)
    return Telemetry(ours), theirs


def fly_and_log(path):
    """A short real run through the recorder process, slow enough for it to keep up."""
    telemetry = start_recorder(path)
    flight = Flight(telemetry=telemetry)
    flight.take_off(altitude=0.3)
    flight.run(0.5, pitch=0.5, yaw=0.5)
    flight.run(0.1, throttle=-1.0, arm=False)
    return flight, telemetry


def test_phases_match_the_controller():
    assert PHASES == tuple(phase.value for phase in Phase)


def test_one_tick_per_step_in_every_phase():
    telemetry = ListTelemetry()
    flight = Flight(telemetry=telemetry)
    flight.take_off(altitude=1.0)
    flight.rc.alive = False
    flight.run(config.RC_TIMEOUT_S + 0.05)
    flight.source.alive = False
    flight.run(config.POSE_TIMEOUT_S + 0.05)
    flight.rc.alive = True
    flight.run(0.1, throttle=-1.0, arm=False)
    assert len(telemetry.ticks) == flight.fc._ticks
    assert {tick.phase for tick in telemetry.ticks} == set(PHASES)
    assert telemetry.events[0].startswith("RC lost: landing by itself")
    assert telemetry.events[1].startswith("Camera pose lost: descending blind")
    assert telemetry.events[2:] == ["Disarmed: arm switch off"]
    # Nothing is commanded any more once disarmed.
    assert telemetry.ticks[-1].command.collective == 0 and telemetry.ticks[-1].setpoint.v_up == 0


def test_refused_arming_is_reported():
    telemetry = ListTelemetry()
    flight = Flight(telemetry=telemetry)
    flight.run(0.1, throttle=0.0, arm=False)
    flight.run(0.1, throttle=0.0, arm=True)
    assert telemetry.events == ["Arming refused: throttle not low"]


def test_row_survives_the_socket_and_has_no_state_before_the_first_sample():
    telemetry, received = socket_pair()
    flight = Flight(telemetry=telemetry)
    flight.source.alive = False
    flight.run(flight.period)
    row = dict(zip(COLUMNS, decode(received.recv(4096))))
    assert row["t"] == 0 and np.isnan(row["phi"]) and np.isnan(row["pose_age"])
    assert row["ch2"] == flight.rc.channels[2]
    page = dict(zip(PAGE_COLUMNS, page_row(row.values())))
    json.dumps(page, allow_nan=False)
    assert page["pose_age"] > config.POSE_TIMEOUT_S


@pytest.mark.parametrize("break_it", [
    lambda received: received.close(),   # the recorder died
    lambda received: None,               # the recorder hangs: the socket fills up
], ids=["dead", "hanging"])
def test_a_broken_recorder_does_not_disturb_the_flight(break_it):
    telemetry, received = socket_pair()
    flight = Flight(telemetry=telemetry)
    flight.take_off(altitude=0.5)
    break_it(received)
    reference = Flight()
    reference.take_off(altitude=0.5)
    for f in (flight, reference):
        f.run(10.0, pitch=0.5)
    assert flight.fc.phase is Phase.FLYING
    assert flight.sim.pos == pytest.approx(reference.sim.pos)


def test_a_failing_recorder_process_only_warns(monkeypatch, tmp_path, caplog):
    monkeypatch.setattr("sys.executable", "/bin/false")
    telemetry = start_recorder(tmp_path / "flight.csv")
    assert "did not start" in caplog.text
    Flight(telemetry=telemetry).run(0.1)
    telemetry.close()


def test_log_is_complete_and_replays(tmp_path):
    path = tmp_path / "flight.csv"
    flight, telemetry = fly_and_log(path)
    telemetry.close()
    assert telemetry.dropped + len(load_log(path)[1]) == flight.fc._ticks
    meta, rows, events = load_log(path)
    assert meta["config"]["MASS"] == config.MASS and np.shape(meta["gain"]) == (4, 9)
    assert rows[0, 0] == 0 and [e["label"] for e in events] == ["Disarmed: arm switch off"]

    recording = log_recording(path)
    assert [e["label"] for e in recording["events"]][:2] == ["Settling", "Idle"]
    assert "v_fwd" not in recording["columns"]
    render([recording])


def test_log_survives_a_power_cut(tmp_path):
    path = tmp_path / "flight.csv"
    _, telemetry = fly_and_log(path)
    telemetry.close()
    whole = len(load_log(path)[1])
    path.write_bytes(path.read_bytes()[:-20])
    assert 0 < len(load_log(path)[1]) < whole


@pytest.mark.parametrize("angles", [(0.3, -0.2, 1.0), (-1.2, 0.7, -2.5), (3.0, 0.1, 0.0)])
def test_quaternion_is_the_inverse_of_attitude(angles):
    assert attitude(quaternion(*angles)) == pytest.approx(angles)


def test_page_row_matches_the_simulated_drone():
    telemetry, received = socket_pair()
    flight = Flight(telemetry=telemetry)
    flight.source.pose_offset[:] = 0
    flight.arm()
    while True:  # empty the socket
        try:
            received.recv(4096)
        except BlockingIOError:
            break
    flight.rc.set(throttle=0.5, roll=0.4, yaw=0.6)
    for _ in range(300):
        flight.fc.step()
        row = dict(zip(PAGE_COLUMNS, page_row(decode(received.recv(4096)))))
        now, quat = flight.clock.t, flight.sim.quat.copy()
        flight.sim.advance(flight.motor_output(), flight.period)
        flight.clock.t = now + flight.period
    drawn = np.array([row[name] for name in ("qx", "qy", "qz", "qw")])
    assert abs(drawn @ quat) == pytest.approx(1.0, abs=1e-3)  # heading is up to one camera frame old
    assert row["stick_roll"] == pytest.approx(0.4, abs=0.01) and row["y"] > 0


def test_live_view_streams_history_then_news():
    feed = live_view.LiveFeed()
    telemetry, received = socket_pair()
    flight = Flight(telemetry=telemetry)

    def fly(seconds, **sticks):
        for _ in range(round(seconds / flight.period)):
            flight.run(flight.period, **sticks)
            feed.add(decode(received.recv(4096)))

    fly(0.2, throttle=-1.0, arm=False)
    fly(0.2, throttle=-1.0, arm=True)
    server = live_view.serve(feed, 0)
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}"
        assert b"EventSource" in urllib.request.urlopen(url, timeout=5).read()
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(url + "/../drone.py", timeout=5)
        with urllib.request.urlopen(url + "/stream", timeout=5) as stream:
            def message():
                line = stream.readline()
                stream.readline()
                return json.loads(line.removeprefix(b"data: "))

            first = message()
            assert first["reset"] and len(first["rows"]) == 20
            assert [e["label"] for e in first["events"]] == ["Settling"]
            fly(0.1)
            rows = []
            while len(rows) < 5:
                news = message()
                assert not news["reset"]
                rows += news["rows"]
            assert rows[0][0] > first["rows"][-1][0]
    finally:
        server.shutdown()
        server.server_close()
