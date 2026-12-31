# Presence of this file at the repo root makes pytest add the repo root to
# sys.path (no __init__.py anywhere), so tests can `import robots...` etc.
# the same way webapp/server.py does, without a package/setup.py.

import pytest


@pytest.fixture(autouse=True)
def setup_file(tmp_path, monkeypatch):
    """Tests use the default robot setup, never the one saved for the real robot."""
    path = tmp_path / "robot_setup.json"
    monkeypatch.setattr("webapp.server.SETUP_FILE", str(path))
    return path
