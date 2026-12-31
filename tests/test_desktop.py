import runpy
import socket
import threading
import time
import types

import pytest

pytest.importorskip("fcntl")
import app as launcher  # noqa: E402
import desktop  # noqa: E402


@pytest.fixture(autouse=True)
def own_app(tmp_path, monkeypatch):
    """A free port and temp profile, so a test never touches the real app."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    monkeypatch.setattr(desktop, "PORT", port)
    monkeypatch.setattr(desktop, "URL", f"http://127.0.0.1:{port}")
    monkeypatch.setattr(desktop, "PROFILE", str(tmp_path / "profile"))
    desktop.RUNNER.mark_home()
    yield
    desktop.RUNNER.mark_home()


def _wait(condition, timeout=8):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.02)


def test_window_uses_its_own_chrome_profile(monkeypatch):
    calls = []
    monkeypatch.setattr(desktop.subprocess, "run", calls.append)
    desktop.show_window()
    assert calls[0][:3] == ["google-chrome", f"--app={desktop.URL}", f"--user-data-dir={desktop.PROFILE}"]


def test_closing_the_window_stops_the_app(monkeypatch):
    seen = []
    monkeypatch.setattr(desktop, "show_window", lambda: seen.append(desktop.is_running()))
    assert not desktop.is_running()
    desktop.main()
    assert seen == [True] and not desktop.is_running()


def test_app_stays_on_until_the_marker_is_at_zero(monkeypatch):
    monkeypatch.setattr(desktop.RUNNER, "_position", ("Spooler", 1.0, 2.0))
    monkeypatch.setattr(desktop, "show_window", lambda: None)
    survived = []

    def later():
        _wait(desktop.is_running)
        time.sleep(1.5)
        survived.append(desktop.is_running())
        desktop.RUNNER.mark_home()

    thread = threading.Thread(target=later)
    thread.start()
    desktop.main()
    thread.join(5)
    assert survived == [True] and not desktop.is_running()


def test_app_stays_on_while_another_window_is_open(tmp_path, monkeypatch):
    monkeypatch.setattr(desktop, "show_window", lambda: None)
    server = types.SimpleNamespace(started=True, should_exit=False)
    with open(tmp_path / "lock", "w") as mine, open(tmp_path / "lock", "w") as other:
        assert desktop.try_lock(other) and not desktop.try_lock(mine)
        thread = threading.Thread(target=desktop.run_window, args=(server, mine), daemon=True)
        thread.start()
        time.sleep(0.3)
        assert not server.should_exit
        desktop.fcntl.flock(other, desktop.fcntl.LOCK_UN)
        thread.join(5)
        assert server.should_exit


@pytest.mark.parametrize("state, can_quit", [("idle", True), ("done", True), ("running", False), ("paused", False)])
def test_app_never_quits_during_a_run(monkeypatch, state, can_quit):
    monkeypatch.setattr(desktop.RUNNER, "status", lambda: {"state": state, "at_home": True})
    assert desktop.can_quit() is can_quit


def test_icon_reuses_an_app_that_is_already_running(monkeypatch):
    windows = []
    monkeypatch.setattr(desktop, "is_running", lambda: True)
    monkeypatch.setattr(desktop, "show_window", lambda: windows.append(1))
    monkeypatch.setattr(desktop.uvicorn, "Server", lambda config: pytest.fail("started a second server"))
    desktop.main()
    assert windows == [1]


def test_terminal_launcher_serves_this_computer_only(monkeypatch):
    calls, timers = [], []
    monkeypatch.setattr(launcher.uvicorn, "run", lambda app, **kw: calls.append(kw))
    monkeypatch.setattr(launcher.threading, "Timer",
                        lambda *a: timers.append(a) or types.SimpleNamespace(start=lambda: None))
    runpy.run_path(launcher.__file__, run_name="__main__")
    assert calls == [{"host": "127.0.0.1", "port": 8000}]
    assert timers[0][2] == ["http://127.0.0.1:8000"]
