import os
import shutil

import pytest
from fastapi.testclient import TestClient

from comms.CommsBase import CommsError
from core import firmware
from webapp import server

client = TestClient(server.app)


@pytest.fixture
def cli(tmp_path, monkeypatch):
    """A stand-in arduino-cli that logs its arguments; returns (log, set_result)."""
    path, log = tmp_path / "arduino-cli", tmp_path / "log"

    def set_result(output="", code=0, only="upload"):
        path.write_text(f"""#!/bin/sh
echo "$@" >> '{log}'
[ "$1" = {only} ] || exit 0
cat <<'END'
{output}
END
exit {code}
""")
        path.chmod(0o755)

    set_result()
    monkeypatch.setattr(firmware, "_cli", lambda: str(path))
    return log, set_result


def _run(**request):
    assert client.post("/api/firmware", json={"port": "/dev/ttyX", **request}).status_code == 200
    server.RUNNER.wait(10)
    return client.get("/api/run").json()


def test_builds_then_uploads_to_the_chosen_board(cli):
    s = _run(board="mega")
    assert (s["state"], s["index"], s["total"], s["meta"]["kind"]) == ("done", 2, 2, "firmware")
    assert cli[0].read_text().splitlines() == [
        f"compile -b arduino:avr:mega {firmware.SKETCH}",
        f"upload -b arduino:avr:mega --port=/dev/ttyX {firmware.SKETCH}"]


def test_simulated_port_only_builds(cli):
    assert _run(port="simulated")["state"] == "done"
    assert [line.split()[0] for line in cli[0].read_text().splitlines()] == ["compile"]


def test_a_failed_build_is_never_uploaded(cli):
    cli[1]("plotter.ino:5: error: expected ';'", code=1, only="compile")
    s = _run()
    assert s["state"] == "error" and "didn't compile" in s["error"] and "expected ';'" in s["error"]
    assert "upload" not in cli[0].read_text()


@pytest.mark.parametrize("output, message", [
    ('OS error: cannot open port /dev/ttyX: Permission denied', "dialout"),
    ("OS error: cannot open port /dev/ttyX: No such file or directory", "Is the board plugged in"),
    ("OS error: cannot open port /dev/ttyX: Device or resource busy", "in use by another program"),
    ("Warning: attempt 10 of 10: not in sync: resp=0x00", "didn't answer"),
    ("Error: programmer is not responding", "didn't answer"),
    ("something new", "something new"),
    ("", "stopped with code 1"),
])
def test_upload_failures_are_explained(cli, output, message):
    cli[1](output, code=1)
    s = _run()
    assert s["state"] == "error" and message in s["error"] and s["index"] == 1


def test_missing_or_stuck_tool_is_explained(cli, monkeypatch):
    def stuck(*args, **kwargs):
        raise firmware.subprocess.TimeoutExpired("arduino-cli", 1)

    monkeypatch.setattr(firmware.subprocess, "run", stuck)
    with pytest.raises(CommsError, match="too long"):
        firmware.build("uno")
    monkeypatch.undo()
    monkeypatch.setattr(firmware.shutil, "which", lambda name: None)
    with pytest.raises(CommsError, match="isn't installed"):
        firmware.build("uno")


def test_nothing_else_can_use_the_robot_during_an_upload():
    import threading
    gate = threading.Event()
    server.RUNNER.start_tasks([lambda: gate.wait(5)])
    try:
        assert client.post("/api/firmware", json={"port": "simulated"}).status_code == 409
        assert client.post("/api/run/jog", json={"port": "simulated", "left": 1, "right": 0, "press": True}).status_code == 409
    finally:
        gate.set()
        server.RUNNER.wait(5)
    assert server.RUNNER.status()["state"] == "done"


def test_unknown_board_is_refused():
    assert client.post("/api/firmware", json={"port": "simulated", "board": "nano"}).status_code == 422


@pytest.mark.skipif(not (shutil.which("arduino-cli") or os.path.exists(os.path.expanduser("~/.local/bin/arduino-cli"))),
                    reason="needs arduino-cli")
@pytest.mark.parametrize("board", list(firmware.BOARDS))
def test_the_real_sketch_builds(board):
    firmware.build(board)
