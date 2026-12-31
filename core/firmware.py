"""Builds the Arduino sketch and uploads it to the board, with arduino-cli."""

import os
import shutil
import subprocess

from comms.CommsBase import CommsError
from comms.SerialComms import permission_help

SKETCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "firmware", "plotter")
BOARDS = {"uno": "arduino:avr:uno", "mega": "arduino:avr:mega"}
TIMEOUT_S = 180


def _cli():
    # The desktop icon's PATH may not include ~/.local/bin.
    path = shutil.which("arduino-cli") or shutil.which(os.path.expanduser("~/.local/bin/arduino-cli"))
    if not path:
        raise CommsError("arduino-cli isn't installed. See 'Upload firmware' in the README.")
    return path


def _run(*args):
    """Returns what went wrong, or "" when it worked."""
    try:
        done = subprocess.run([_cli(), *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              stdin=subprocess.DEVNULL, text=True, errors="replace", timeout=TIMEOUT_S)
    except subprocess.TimeoutExpired:
        return "it took too long."
    if done.returncode == 0:
        return ""
    return done.stdout.strip() or f"arduino-cli stopped with code {done.returncode}."


def _last_lines(output, n=6):
    return "\n".join(output.splitlines()[-n:])


def build(board):
    problem = _run("compile", "-b", BOARDS[board], SKETCH)
    if problem:
        raise CommsError(f"The firmware didn't compile: {_last_lines(problem)}")


def upload(board, port):
    """Uploads the last build."""
    problem = _run("upload", "-b", BOARDS[board], f"--port={port}", SKETCH)
    if not problem:
        return
    text = problem.lower()
    if "permission denied" in text:
        raise CommsError(permission_help(port))
    if "no such file" in text:
        raise CommsError(f"{port} not found. Is the board plugged in?")
    if "busy" in text:
        raise CommsError(f"{port} is in use by another program. Close it and try again.")
    if any(sign in text for sign in ("not in sync", "not responding", "signature", "timeout", "getsync")):
        raise CommsError("The board didn't answer. Check that the right board and port are chosen, and try another "
                         "USB cable: some only carry power.")
    raise CommsError(f"The upload failed: {_last_lines(problem)}")
