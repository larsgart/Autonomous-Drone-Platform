import os

# One numpy thread per test worker; more only compete for the same cores.
# Must be set before numpy is imported.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import pytest

import drone
from models.telemetry import NullTelemetry


@pytest.fixture(autouse=True)
def no_flight_recorder(monkeypatch):
    """drone.main() in a test must not start a process or write to Logs/."""
    monkeypatch.setattr(drone, "_start_telemetry", lambda live_port: NullTelemetry())
