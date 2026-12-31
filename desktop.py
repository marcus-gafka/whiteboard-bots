"""Opens Whiteboard Bots in its own window. The desktop icon runs this.

Closing the window stops the app too, unless the robot is running or its marker
isn't at zero: the app would forget where the marker is, so it keeps running in
the background and the icon opens it again. Linux only, and needs Google Chrome.
"""

import fcntl
import os
import subprocess
import threading
import time
import urllib.request

import uvicorn

from app import HOST, PORT
from core.runner import ACTIVE_STATES
from webapp.server import RUNNER, app

URL = f"http://{HOST}:{PORT}"
PROFILE = os.path.expanduser("~/.local/share/whiteboard-bots")  # the window's own Chrome profile


def show_window():
    """Returns once the window is closed (or at once if one was already open)."""
    subprocess.run(["google-chrome", f"--app={URL}", f"--user-data-dir={PROFILE}",
                    "--no-first-run", "--no-default-browser-check"])


def is_running():
    try:
        urllib.request.urlopen(URL + "/api/run", timeout=2).close()
        return True
    except OSError:
        return False


def try_lock(lock):
    """The lock is held while a window is open."""
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def can_quit():
    status = RUNNER.status()
    return status["at_home"] and status["state"] not in ACTIVE_STATES


def run_window(server, lock):
    """Shows the window, then stops the server once nothing needs it."""
    while not server.started:
        time.sleep(0.05)
    show_window()
    fcntl.flock(lock, fcntl.LOCK_UN)
    # A window opened later by the icon holds the lock until it is closed.
    while not (can_quit() and try_lock(lock)):
        time.sleep(1)
    server.should_exit = True


def main():
    os.makedirs(PROFILE, exist_ok=True)
    with open(os.path.join(PROFILE, "window.lock"), "w") as lock:
        first = try_lock(lock)
        if not first or is_running():
            show_window()
            return
        server = uvicorn.Server(uvicorn.Config(app, host=HOST, port=PORT, timeout_graceful_shutdown=2))
        threading.Thread(target=run_window, args=(server, lock), daemon=True).start()
        server.run()


if __name__ == "__main__":
    main()
