import time

import pytest
from fastapi.testclient import TestClient

from comms.CommsBase import CommsBase, turn_seconds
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


def test_turn_seconds():
    assert turn_seconds(-1000, 100, 100) == pytest.approx(11)  # 1 s ramps + 9 s cruise
    assert turn_seconds(25, 100, 100) == pytest.approx(1)      # never reaches full speed


class Recorder(CommsBase):
    def __init__(self):
        self.sent = []

    def _transmit(self, command):
        self.sent.append(command)

    def _read_ack(self):
        return "DONE"


@pytest.mark.parametrize("steps", [(500, 0), (0, 500), (500, 500)])
def test_oscillation_alternates_and_releases_the_motors(steps):
    comms, runner = Recorder(), RobotRunner()
    runner.start_oscillation(steps, 100, 50, 2, lambda: comms)
    runner.wait(5)
    assert runner.status()["state"] == "done" and runner.status()["index"] == 4
    a, b = steps
    there, back = f"T {a} {b} 100 50\n", f"T {-a} {-b} 100 50\n"
    assert comms.sent == ["T 0 0 100 50\n", there, back, there, back, "R\n"]


def test_old_firmware_is_reported_before_any_motion():
    class Silent(Recorder):
        def _read_ack(self):
            time.sleep(0.01)
            return ""

    comms, runner = Silent(), RobotRunner()
    runner.ACK_MARGIN_S = 0.05
    runner.start_oscillation((500, 0), 100, 50, 1, lambda: comms)
    runner.wait(5)
    assert runner.status()["state"] == "error" and "plotter.ino" in runner.status()["error"]
    assert comms.sent == ["T 0 0 100 50\n"]


def test_stop_interrupts_a_long_stroke():
    class Spy(SimulatedComms):
        sent = []

        def _transmit(self, command):
            self.sent.append(command)
            super()._transmit(command)

    runner = RobotRunner()
    runner.start_oscillation((100000, 100000), 100, 100, 1, Spy)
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
    assert client.post("/api/gearbox", json={**ok, "motors": "3"}).status_code == 422
    assert client.get("/gearbox").status_code == 200


def test_api_turns_the_chosen_motors_with_the_saved_microstepping(setup_file, monkeypatch):
    setup_file.write_text('{"microsteps": 8}')
    calls = []
    monkeypatch.setattr(server.RUNNER, "start_oscillation", lambda steps, *a: calls.append(steps))
    for motors in ("1", "2", "both"):
        client.post("/api/gearbox", json={"port": "simulated", "spool_revs": 1, "motors": motors})
    n = 200 * 8 * 3.5
    assert calls == [[n, 0], [0, n], [n, n]]
