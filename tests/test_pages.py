"""The web pages' scripts, checked in headless Chrome by pages.mjs. The app they
use is a separate one with temp folders and only the simulated robot."""

import json
import os
import re
import shutil
import socket
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "pages.mjs")
with open(SCRIPT, encoding="utf-8") as f:
    NAMES = re.findall(r'^test\("(.+?)"', f.read(), re.M)

APP = """
import sys, uvicorn
from webapp import server
from core import firmware
port, folder = int(sys.argv[1]), sys.argv[2]
server.SETUP_FILE, server.TRAJECTORY_DIR = folder + "/robot_setup.json", folder + "/trajectories"
def arduino(command, *args):                        # a stand-in for arduino-cli
    import time
    if command == "upload":
        time.sleep(0.6)
        return "avrdude: stk500_getsync(): not in sync" if "--port=/dev/ttyBAD" in args else ""
    return ""
firmware._run = arduino
server.serial_list_ports.comports = lambda: []      # never a real robot
uvicorn.run(server.app, port=port, log_level="error")
"""


def _node_ready():
    """Node 22 or newer, which has WebSocket built in."""
    node = shutil.which("node")
    if not node:
        return False
    version = subprocess.run([node, "--version"], capture_output=True, text=True).stdout
    return int(version.strip().lstrip("v").split(".")[0]) >= 22


pytestmark = pytest.mark.skipif(not (shutil.which("google-chrome") and _node_ready()),
                                reason="needs Google Chrome and Node 22")


@pytest.fixture(scope="module")
def results(tmp_path_factory):
    folder = str(tmp_path_factory.mktemp("pages"))
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    app = subprocess.Popen([sys.executable, "-c", APP, str(port), folder], cwd=os.path.dirname(HERE))
    try:
        done = subprocess.run(["node", SCRIPT, f"http://127.0.0.1:{port}", folder],
                              capture_output=True, text=True, timeout=120)
        assert done.returncode == 0, done.stderr
        return json.loads(done.stdout)
    finally:
        app.terminate()
        app.wait(10)


@pytest.mark.parametrize("name", NAMES)
def test_page(results, name):
    assert results[name] == "ok"
