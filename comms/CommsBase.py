import abc
import math
import time

from Constants import Constants as c


class CommsError(Exception):
    """Transport-level failure talking to the robot (message is user-facing)."""


class CommsTimeout(CommsError):
    """The robot didn't acknowledge a command in time."""


def turn_seconds(steps, steps_per_sec, accel):
    """How long a ramped move takes: up to speed, cruise, back down."""
    steps = abs(steps)
    if steps < steps_per_sec ** 2 / accel:  # never reaches full speed
        return 2 * math.sqrt(steps / accel)
    return steps / steps_per_sec + steps_per_sec / accel


class CommsBase(abc.ABC):
    """Wire protocol for sending step commands to a plotter: one
    "steps1 steps2 interval\\n" line per move, then block until the robot
    replies with the ack token. Subclasses implement only the transport."""

    def send_steps(self, steps1: int, steps2: int, interval: int, timeout: float | None = None) -> None:
        """Send one move and block until the robot acks it.

        timeout: seconds to wait for the ack before raising CommsTimeout
        (None = wait forever). _read_ack() must return periodically (e.g. ""
        on a read timeout) for the deadline to be checked.
        """
        self._command(f"{steps1} {steps2} {interval}\n", timeout)

    def turn(self, steps1: int, steps2: int, steps_per_sec: int, accel: int, timeout: float | None = None,
             should_stop=lambda: False) -> None:
        """Turn one or both motors with speed ramps; the busier one runs at
        steps_per_sec. When should_stop() turns true they are told to slow
        down and stop early."""
        self._command(f"T {steps1} {steps2} {steps_per_sec} {accel}\n", timeout, should_stop)

    def release(self, timeout: float | None = None) -> None:
        """Switch the motors off so they turn freely."""
        self._command("R\n", timeout)

    def _command(self, command, timeout, should_stop=lambda: False):
        self._transmit(command)
        stop_sent = False
        deadline = None if timeout is None else time.monotonic() + timeout
        while self._read_ack() != c.ACK_TOKEN:
            if not stop_sent and should_stop():
                self._transmit("S\n")
                stop_sent = True
            if deadline is not None and time.monotonic() > deadline:
                raise CommsTimeout(f"No '{c.ACK_TOKEN}' from the robot within {timeout:.1f}s of sending '{command.strip()}'.")

    @abc.abstractmethod
    def _transmit(self, command: str) -> None:
        """Send the raw command string over this backend's transport."""

    @abc.abstractmethod
    def _read_ack(self) -> str:
        """Block for and return the next whitespace-stripped line of input."""

    def prepare(self) -> None:
        """Run once after connecting, before any commands are sent."""

    def close(self) -> None:
        pass
