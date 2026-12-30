import time

import pytest
from fastapi.testclient import TestClient

from comms.CommsBase import CommsBase, jog_seconds
from comms.SimulatedComms import SimulatedComms
from core import gearbox
from core.runner import RobotRunner
from webapp import server

client = TestClient(server.app)


def test_twenty_spool_turns_is_seventy_motor_turns():
    steps, speed, _ = gearbox.oscillation(20, 20, 16)
    assert steps == 70 * 200 * 16
    assert speed == pytest.approx(70 / 60 * 200 * 16, abs=1)


def test_speed_beyond_the_uno_is_refused():
    with pytest.raises(gearbox.GearboxError, match="43 spool RPM"):
        gearbox.oscillation(20, 60, 16)


def test_jog_seconds():
    assert jog_seconds(-1000, 100, 100) == pytest.approx(11)  # 1 s ramps + 9 s cruise
    assert jog_seconds(25, 100, 100) == pytest.approx(1)      # never reaches full speed


class Recorder(CommsBase):
    def __init__(self):
        self.sent = []

    def _transmit(self, command):
        self.sent.append(command)

    def _read_ack(self):
        return "DONE"


def test_oscillation_alternates_and_releases_the_motor():
    comms, runner = Recorder(), RobotRunner()
    runner.start_oscillation(500, 100, 50, 2, lambda: comms)
    runner.wait(5)
    assert runner.status()["state"] == "done" and runner.status()["index"] == 4
    assert comms.sent == ["R\n", "J 500 100 50\n", "J -500 100 50\n", "J 500 100 50\n", "J -500 100 50\n", "R\n"]


def test_stop_interrupts_a_long_stroke():
    class Spy(SimulatedComms):
        sent = []

        def _transmit(self, command):
            self.sent.append(command)
            super()._transmit(command)

    runner = RobotRunner()
    runner.start_oscillation(100000, 100, 100, 1, Spy)
    deadline = time.monotonic() + 5
    while len(Spy.sent) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    runner.stop()
    runner.wait(3)
    assert runner.status()["state"] == "stopped" and runner.status()["index"] == 0
    assert Spy.sent[-2:] == ["S\n", "R\n"]


def test_api_runs_and_validates():
    ok = {"port": "simulated", "spool_revs": 0.1, "spool_rpm": 40, "cycles": 1}
    assert client.post("/api/gearbox", json=ok).status_code == 200
    server.RUNNER.wait(10)
    assert client.get("/api/run").json()["state"] == "done"
    assert client.post("/api/gearbox", json={**ok, "spool_rpm": 500}).status_code == 400
    assert client.post("/api/gearbox", json={**ok, "microsteps": 3}).status_code == 422
    assert client.get("/gearbox").status_code == 200
