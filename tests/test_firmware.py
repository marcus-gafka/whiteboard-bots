"""The Arduino firmware, compiled for this computer (see firmware_sim.cpp) and
driven by the same code that talks to the real board."""

import os
import shutil
import subprocess

import pytest

from comms.CommsBase import CommsBase, turn_seconds
from core import pipeline
from core.runner import RobotRunner

HERE = os.path.dirname(os.path.abspath(__file__))
SKETCH = os.path.join(HERE, "..", "firmware", "plotter")

pytestmark = pytest.mark.skipif(not shutil.which("g++"), reason="needs g++")


@pytest.fixture(scope="module")
def program(tmp_path_factory):
    path = str(tmp_path_factory.mktemp("firmware") / "plotter")
    subprocess.run(["g++", "-x", "c++", "-w", "-I", SKETCH, "-o", path, os.path.join(HERE, "firmware_sim.cpp")], check=True)
    return path


class Board(CommsBase):
    def __init__(self, program):
        self.process = subprocess.Popen([program], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def _transmit(self, command):
        self.process.stdin.write(command)

    def _read_ack(self):
        return self.process.stdout.readline().strip()

    def state(self):
        """(steps1, steps2, seconds the last command took, motors on)"""
        self._transmit("?\n")
        s1, s2, us, on = map(int, self._read_ack().split())
        return s1, s2, us / 1e6, bool(on)

    def quit(self):
        self.process.stdin.close()
        self.process.wait(5)
        self.process.stdout.close()


@pytest.fixture
def board(program):
    board = Board(program)
    yield board
    board.quit()


@pytest.mark.parametrize("steps", [(1000, -370), (-5, 900), (0, 40), (7, 7)])
def test_move_makes_every_step_in_the_time_asked(board, steps):
    board.send_steps(*steps, 500)
    s1, s2, seconds, on = board.state()
    assert (s1, s2) == steps and on
    assert seconds == pytest.approx(0.5, abs=0.01)


def test_move_without_steps_is_acknowledged(board):
    board.send_steps(0, 0, 0)
    assert board.state()[:2] == (0, 0)


@pytest.mark.parametrize("steps", [(32000, 0), (0, -32000), (32000, 32000), (900, -300)])
def test_ramped_turn_makes_every_step_on_the_chosen_motors(board, steps):
    board.turn(*steps, 3200, 3200)
    s1, s2, seconds, _ = board.state()
    assert (s1, s2) == steps
    assert seconds == pytest.approx(turn_seconds(max(map(abs, steps)), 3200, 3200), rel=0.12)


def test_stop_ramps_down_early_and_keeps_the_motors_together(board):
    board._transmit("!3000\n")                  # S arrives 3 s into the turn
    board.turn(320000, 320000, 3200, 3200)
    s1, s2, seconds, _ = board.state()
    assert s1 == s2 and 0 < s1 < 12000
    assert 3 < seconds < 4.2


def test_release_switches_the_motors_off(board):
    board.send_steps(10, 10, 10)
    assert board.state()[3]
    board.release()
    assert not board.state()[3]


def test_unknown_commands_get_no_answer(board):
    for text in ("S\n", "J 100 100 100\n", "T 100 100 0 0\n", "hello\n", "\n"):
        board._transmit(text)
    assert board.state()[:2] == (0, 0)          # the next line read is the state, not a DONE


def test_overlong_line_does_not_break_the_next_command(board):
    board._transmit("x" * 200 + "\n")
    board.send_steps(5, 6, 10)
    assert board.state()[:2] == (5, 6)


def test_a_whole_drawing_and_the_way_home(program):
    bot = pipeline.make_robot("Spooler")
    pieces = [[(0, 0), (10, 0), (10, 6)], [(4, 4), (0, 6)]]
    p = pipeline.plan(bot, pieces)
    angles = [(t1, t2) for _, _, t1, t2 in p["trajectory"]]
    home = bot.ik(*bot.START_XY)
    commands = p["commands"] + [bot.calc_steps(*angles[-1], *home)]
    board, runner = Board(program), RobotRunner()
    board.close = lambda: None                  # keep it for the check below
    runner.start(p["commands"], angles, lambda: board, "Spooler")
    runner.wait(20)
    assert runner.status()["state"] == "done", runner.status()
    expected = [-round((a - h) * bot.STEPS_PER_REV / 360) for a, h in zip(angles[-1], home)]
    assert list(board.state()[:2]) == expected
    board.send_steps(*commands[-1])
    assert board.state()[:2] == (0, 0)
    board.quit()


def test_gearbox_test_ends_where_it_started_with_the_motors_off(program):
    board, runner = Board(program), RobotRunner()
    board.close = lambda: None
    runner.start_oscillation((1600, 1600), 1600, 1600, 3, lambda: board)
    runner.wait(20)
    assert runner.status()["state"] == "done", runner.status()
    s1, s2, _, on = board.state()
    assert (s1, s2, on) == (0, 0, False)
    board.quit()
