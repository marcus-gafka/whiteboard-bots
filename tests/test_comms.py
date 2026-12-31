import pytest

from comms.CommsBase import CommsBase
from comms.SimulatedComms import SimulatedComms


def test_commsbase_cannot_be_instantiated_directly():
    with pytest.raises(TypeError):
        CommsBase()


def test_commsbase_subclass_missing_abstract_methods_cannot_be_instantiated():
    class Incomplete(CommsBase):
        def _transmit(self, command):
            pass
        # _read_ack intentionally not implemented

    with pytest.raises(TypeError):
        Incomplete()


class FakeTransportComms(CommsBase):
    """In-memory stand-in for a real transport, to test the shared
    send_steps() template method without touching serial/sockets."""

    def __init__(self, acks):
        self.sent = []
        self._acks = iter(acks)

    def _transmit(self, command):
        self.sent.append(command)

    def _read_ack(self):
        return next(self._acks)


def test_send_steps_formats_command_and_waits_for_ack_token():
    comms = FakeTransportComms(acks=["", "not yet", "DONE"])
    comms.send_steps(5, -3, 120)
    assert comms.sent == ["5 -3 120\n"]


def test_prepare_defaults_to_a_noop():
    comms = FakeTransportComms(acks=["DONE"])
    comms.prepare()  # must not raise


def test_simulated_comms_acks_after_the_move_duration():
    import time
    comms = SimulatedComms()
    t = time.monotonic()
    comms.send_steps(5, -3, 50, timeout=1)
    assert time.monotonic() - t >= 0.05


def test_closing_the_port_does_not_reset_the_board():
    termios = pytest.importorskip("termios")
    import os
    from comms.SerialComms import SerialComms
    master, slave = os.openpty()
    try:
        attrs = termios.tcgetattr(slave)
        attrs[2] |= termios.HUPCL
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        SerialComms(os.ttyname(slave), 9600, reset_delay=0).close()
        assert not termios.tcgetattr(slave)[2] & termios.HUPCL
    finally:
        os.close(master)
        os.close(slave)


class BrokenPort:
    """A pyserial port that opens, then fails like an unplugged cable."""

    def fileno(self):
        return -1

    def write(self, data):
        import serial
        raise serial.SerialException("device disconnected")

    def readline(self):
        import serial
        raise serial.SerialException("device disconnected")


@pytest.mark.parametrize("error, message", [
    ("[Errno 13] Permission denied: '/dev/ttyX'", "dialout"),
    ("[Errno 2] No such file or directory: '/dev/ttyX'", "Is the robot plugged in"),
    ("Device or resource busy", "Could not open /dev/ttyX"),
])
def test_serial_open_failures_are_explained(monkeypatch, error, message):
    from comms import SerialComms as module
    from comms.CommsBase import CommsError

    def refuse(*args, **kwargs):
        raise module.serial.SerialException(error)

    monkeypatch.setattr(module.serial, "Serial", refuse)
    with pytest.raises(CommsError, match=message):
        module.SerialComms("/dev/ttyX", 9600)


def test_unplugging_the_cable_is_reported(monkeypatch):
    from comms import SerialComms as module
    from comms.CommsBase import CommsError
    monkeypatch.setattr(module.serial, "Serial", lambda *a, **k: BrokenPort())
    monkeypatch.setattr(module, "termios", None)      # as on Windows
    comms = module.SerialComms("/dev/ttyX", 9600)
    with pytest.raises(CommsError, match="Lost connection to /dev/ttyX"):
        comms.send_steps(1, 1, 1)
    with pytest.raises(CommsError, match="Lost connection to /dev/ttyX"):
        comms._read_ack()


def test_port_without_modem_control_still_opens(monkeypatch):
    from comms import SerialComms as module
    termios = pytest.importorskip("termios")

    def refuse(fd):
        raise termios.error("not supported")

    monkeypatch.setattr(module.serial, "Serial", lambda *a, **k: BrokenPort())
    monkeypatch.setattr(module.termios, "tcgetattr", refuse)
    module.SerialComms("/dev/ttyX", 9600)


def test_simulated_release_is_answered_at_once():
    SimulatedComms().release(timeout=1)
