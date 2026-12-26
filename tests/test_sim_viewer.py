"""The replay tool: what its scenarios claim is what the simulator does."""

import json
import re

import numpy as np
import pytest

from models import config
from tools import sim_viewer, viewer_page


def column(recording, name):
    i = recording["columns"].index(name)
    return np.array([row[i] for row in recording["rows"]])


def test_showcase_flies_hard_holds_in_the_wind_and_lands_softly():
    r = sim_viewer.record("showcase")
    t, speed = column(r, "t"), np.hypot(column(r, "v_fwd"), column(r, "v_right"))
    labels = {e["label"]: e["t"] for e in r["events"]}
    airborne = (t > 1.0) & (t < labels["Landing"])
    assert column(r, "y")[airborne].min() > 0.2
    assert speed.max() > 1.5
    gust = (t >= labels["Wind builds to 5 m/s, hands off"]) & (t < labels["Leaning into the wind, it holds"])
    holding = speed[np.searchsorted(t, labels["Shoved while holding in the wind"]) - 1]
    assert speed[gust].max() > 0.2 and holding < 0.05
    assert any(label.startswith("Touches down") for label in labels)
    assert column(r, "phase")[-1] == "disarmed"


def test_showcase_2_survives_the_torture_and_restores_the_limits():
    limits = (config.MAX_TILT, config.MAX_HORIZONTAL_SPEED, config.MAX_CLIMB_RATE, config.MAX_YAW_RATE,
              config.TILT_CUTOFF)
    r = sim_viewer.record("showcase-2")
    t, labels = column(r, "t"), {e["label"]: e["t"] for e in r["events"]}
    airborne = (t > 1.0) & (t < labels["Limps home on the bad motor"])
    assert column(r, "y")[airborne].min() > 0.2
    kick = labels["Kicked into a triple roll"]
    roll = np.radians(column(r, "phi")[(t >= kick) & (t < kick + 2)])
    assert abs(np.unwrap(roll)[-1]) / (2 * np.pi) == pytest.approx(3, abs=0.1)
    assert any(label.startswith("Touches down") for label in labels)
    assert column(r, "phase")[-1] == "disarmed"
    assert limits == (config.MAX_TILT, config.MAX_HORIZONTAL_SPEED, config.MAX_CLIMB_RATE, config.MAX_YAW_RATE,
                      config.TILT_CUTOFF)


def test_wind_scenario_drifts_then_holds_with_centred_sticks():
    r = sim_viewer.record("wind")
    assert not column(r, "sp_right").any()
    assert column(r, "v_right").max() > 0.15
    assert abs(column(r, "v_right")[-1]) < 0.05
    assert column(r, "wind_x")[0] == 0.0 and column(r, "wind_x")[-1] == 4.0


def test_low_throttle_is_no_command_until_flying():
    r = sim_viewer.record("takeoff")
    flying = column(r, "phase") == "flying"
    assert not column(r, "sp_up")[~flying].any()
    assert column(r, "sp_up")[flying].max() > 0


def test_camera_jump_fools_neither_the_estimate_nor_the_drone():
    r = sim_viewer.record("pose-jump")
    assert np.abs(column(r, "est_right")).max() < 0.05
    assert np.abs(column(r, "v_right")).max() < 0.05
    assert column(r, "phase")[-1] == "flying"


def test_vision_loss_scenario_descends_level_and_lands_slower_than_a_fall():
    r = sim_viewer.record("vision-loss")
    labels = [e["label"] for e in r["events"]]
    assert labels[:2] == ["Camera tracking lost", "Descending"]
    assert float(re.search(r"at ([\d.]+) m/s", labels[2])[1]) < 2.0  # a fall from 3 m: 7.7 m/s
    assert labels[3:] == ["Pilot switches off", "Disarmed"]
    assert column(r, "tilt").max() < 2.0
    assert column(r, "y")[-1] == 0.0


def test_rc_loss_scenario_brakes_lands_softly_and_stops_the_motors():
    r = sim_viewer.record("rc-loss")
    labels = [e["label"] for e in r["events"]]
    assert labels[1] == "Landing" and labels[2].startswith("Touches down") and labels[3:] == ["Disarmed"]
    assert np.hypot(column(r, "v_fwd"), column(r, "v_right"))[-1] < 0.05
    assert column(r, "sp_up")[column(r, "phase") == "landing"].max() == -config.LANDING_SINK_RATE


def test_flip_scenario_is_cut_off_and_falls():
    r = sim_viewer.record("flip")
    labels = [e["label"] for e in r["events"]]
    assert column(r, "tilt").max() > 150
    assert labels[:2] == ["Knocked upside down", "Disarmed"]
    assert labels[2].startswith("Hits the ground")


def test_stuck_scenario_stops_the_motors():
    r = sim_viewer.record("stuck")
    assert column(r, "phase")[-1] == "disarmed"
    assert max(column(r, f"m{i}")[-1] for i in range(4)) < 0.1


def test_wanted_tilt_stays_within_the_limit_and_the_sticks_are_recorded():
    r = sim_viewer.record("sticks")
    limit = np.degrees(config.MAX_TILT)
    assert np.abs(column(r, "want_theta")).max() <= limit + 1e-3
    # forward stick, forward command, nose-down lean
    start = column(r, "t") < 0.5
    assert column(r, "stick_pitch")[start].max() == pytest.approx(0.6)
    assert column(r, "want_theta")[start].max() > 5
    assert column(r, "theta")[start].max() > 5


def test_prop_speed_matches_the_thrust_that_holds_hover():
    r = sim_viewer.record("upset")
    rev_per_s = column(r, "rpm0")[-1] / 60
    thrust = (viewer_page.THRUST_COEFFICIENT * viewer_page.AIR_DENSITY * rev_per_s ** 2
              * viewer_page.PROP_DIAMETER ** 4)
    assert 4 * thrust == pytest.approx(config.MASS * config.G, rel=0.01)


def test_page_embeds_recordings_and_cannot_be_broken_by_a_label():
    r = {"id": "x", "title": "</script>", "description": "", "maxTilt": 20.0, "columns": ["t"], "rows": [[0.0]], "events": []}
    page = sim_viewer.render([r])
    data = json.loads(re.search(r'id="data">(.*)</script>', page)[1])
    assert data["recordings"] == [r]
    assert page.count("</script>") == sim_viewer.render([]).count("</script>")


def test_unknown_scenario_is_rejected():
    with pytest.raises(SystemExit):
        sim_viewer.main(["--only", "nope"])
