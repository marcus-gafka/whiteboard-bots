import time

from comms.CommsBase import CommsBase, turn_seconds
from Constants import Constants as c


class SimulatedComms(CommsBase):
    """Stand-in robot for the web app's "Simulated (no robot)" port: acks
    each move after its real duration, through the same protocol path as
    serial, so a run behaves exactly like one on hardware."""

    def __init__(self):
        self._done_at = 0.0

    def _transmit(self, command):
        words = command.split()
        if words[0] == "T":
            steps1, steps2, speed, accel = map(int, words[1:])
            seconds = turn_seconds(max(abs(steps1), abs(steps2)), speed, accel)
        elif words[0] in ("S", "R"):
            seconds = 0
        else:
            seconds = int(words[2]) / 1000
        self._done_at = time.monotonic() + seconds

    def _read_ack(self):
        # Wake periodically, like a serial read timeout, so a turn can be stopped.
        time.sleep(min(0.1, max(0.0, self._done_at - time.monotonic())))
        return c.ACK_TOKEN if time.monotonic() >= self._done_at else ""
