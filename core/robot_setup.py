"""The Spooler's saved geometry (robot_setup.json, written by the setup page)."""

import json
import os
from dataclasses import asdict, fields

from robots.Spooler import SetupError, Spooler, SpoolerSetup


def load(path):
    """The saved setup, or the defaults when nothing has been saved."""
    try:
        with open(path) as f:
            data = json.load(f)
        if data.get("spool_pitch") in (0, 10.995574):  # defaults of earlier versions
            del data["spool_pitch"]
        # Values the setup no longer has are ignored; missing ones get defaults.
        setup = SpoolerSetup(**{f.name: data[f.name] for f in fields(SpoolerSetup) if f.name in data})
        setup.check()
        return setup
    except FileNotFoundError:
        return SpoolerSetup()
    except (ValueError, TypeError) as e:
        raise SetupError(f"{os.path.basename(path)} can't be used: {e}")


def save(path, setup):
    messages, _ = Spooler(setup).problems()
    if messages:
        raise SetupError(" ".join(messages))
    with open(path + ".tmp", "w") as f:
        json.dump(asdict(setup), f, indent=2)
        f.write("\n")
    os.replace(path + ".tmp", path)
