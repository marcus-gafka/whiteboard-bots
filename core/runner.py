"""Background sender: streams a trajectory's step commands to the robot.

Independent of any web framework so it can be tested with fake comms. One
runner drives one physical robot; only one run can be active at a time.

Position tracking: every trajectory assumes the pen starts at the robot's
home (START_XY). The runner records the joint angles reached after each
acknowledged move, so after a stop or error the caller can tell the robot is
*not* home and either send it home or have the user confirm they moved it.
"""

import threading
import time

from comms.CommsBase import CommsError, CommsTimeout, turn_seconds

ACTIVE_STATES = {"connecting", "running", "paused", "stopping"}


class RunnerBusy(Exception):
    pass


class NoComms:
    """For jobs that don't talk to the robot over the runner's connection."""

    def prepare(self):
        pass

    def close(self):
        pass


class RobotRunner:
    # Seconds of slack on top of each move's own duration before declaring
    # the robot unresponsive.
    ACK_MARGIN_S = 5.0
    # How long a jog keeps the connection open for the next key press.
    JOG_IDLE_S = 10.0

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._pause = threading.Event()
        self._stop = threading.Event()
        self._status = {"state": "idle", "index": 0, "total": 0, "error": None, "meta": {}}
        # (robot_name, theta1, theta2) after the last acknowledged move, or
        # None when the pen is (assumed to be) at home.
        self._position = None
        # Whether the user has said where home is since the app started.
        self._homed = False

    # ------------------------------------------------------------- queries
    def status(self):
        with self._lock:
            s = dict(self._status)
            s["meta"] = dict(s["meta"])
            s["at_home"] = self._position is None
            s["homed"] = self._homed
            return s

    def position(self):
        with self._lock:
            return self._position

    # ------------------------------------------------------------- control
    def start(self, commands, angles, open_comms, robot_name, meta=None, ends_at_home=False):
        """commands: [(steps1, steps2, interval_ms)]; angles: [(t1, t2)] after
        each command. open_comms: zero-arg callable returning a CommsBase.
        ends_at_home: the final command returns the pen home (position is
        cleared on success instead of recorded)."""
        if len(commands) != len(angles):
            raise ValueError("commands and angles must be the same length")
        self._launch(self._draw, (list(commands), list(angles), robot_name, ends_at_home),
                     len(commands), open_comms, meta)

    def start_oscillation(self, steps, steps_per_sec, accel, cycles, open_comms, meta=None):
        """Turn the motors forward then back by `steps` (one count per motor, 0
        to leave it still), `cycles` times. Unlike a drawing, this can be
        stopped in the middle of a move."""
        self._launch(self._oscillate, (steps, steps_per_sec, accel, cycles), 2 * cycles, open_comms, meta)

    def start_jog(self, next_move, angles, open_comms, robot_name, meta=None):
        """Jog from `angles` for as long as it's wanted. next_move(t1, t2) gives
        the next short move as (command, angles after it), or None to hold still."""
        self._launch(self._jog, (next_move, angles, robot_name), 0, open_comms, meta)

    def start_tasks(self, tasks, meta=None):
        """Call each of `tasks` in order while nothing else can use the robot.
        They can't be interrupted: stop() has no effect on them."""
        self._launch(self._do_tasks, (tasks,), len(tasks), NoComms, meta)

    def _launch(self, job, args, total, open_comms, meta):
        with self._lock:
            if self._status["state"] in ACTIVE_STATES:
                raise RunnerBusy("The robot is already running.")
            self._pause.clear()
            self._stop.clear()
            self._status = {"state": "connecting", "index": 0, "total": total,
                            "error": None, "meta": dict(meta or {})}
            self._thread = threading.Thread(
                target=self._run, args=(job, args, open_comms),
                name="robot-runner", daemon=True)
            self._thread.start()

    def pause(self):
        with self._lock:
            if self._status["state"] == "running":
                self._pause.set()
                self._status["state"] = "paused"

    def resume(self):
        with self._lock:
            if self._status["state"] == "paused":
                self._pause.clear()
                self._status["state"] = "running"

    def stop(self):
        """Drawings stop after the move in progress finishes; a gearbox test
        slows down and stops right away."""
        with self._lock:
            if self._status["state"] in ACTIVE_STATES:
                self._stop.set()
                self._pause.clear()
                self._status["state"] = "stopping"

    def mark_home(self):
        """User confirms the pen is physically at home."""
        with self._lock:
            if self._status["state"] in ACTIVE_STATES:
                raise RunnerBusy("Can't change position while the robot is running.")
            self._position = None
            self._homed = True

    def forget_home(self):
        """The motors were switched off or turned freely, so home has to be set again."""
        with self._lock:
            self._homed = False

    def wait(self, timeout=None):
        t = self._thread
        if t:
            t.join(timeout)

    # ------------------------------------------------------------- worker
    def _set(self, **kw):
        with self._lock:
            self._status.update(kw)

    def _run(self, job, args, open_comms):
        comms = None
        try:
            comms = open_comms()
            comms.prepare()
            if self._stop.is_set():
                self._set(state="stopped")
                return
            self._set(state="running")

            self._set(state="done" if job(comms, *args) else "stopped")
        except CommsTimeout as e:
            self._set(state="error", error=f"{e} Check the robot, then return it home or confirm its position.")
        except CommsError as e:
            self._set(state="error", error=str(e))
        except Exception as e:  # unexpected: surface rather than leave the UI hanging
            self._set(state="error", error=f"{type(e).__name__}: {e}")
        finally:
            if comms is not None:
                try:
                    comms.close()
                except Exception:
                    pass

    def _may_continue(self):
        """Waits out a pause; False once the run should stop."""
        while self._pause.is_set() and not self._stop.is_set():
            time.sleep(0.05)
        return not self._stop.is_set()

    # Jobs return True when they finished, False when they were stopped.
    def _draw(self, comms, commands, angles, robot_name, ends_at_home):
        for i, (s1, s2, interval) in enumerate(commands):
            if not self._may_continue():
                return False
            comms.send_steps(s1, s2, interval, timeout=interval / 1000 + self.ACK_MARGIN_S)
            with self._lock:
                self._status["index"] = i + 1
                last = i == len(commands) - 1
                self._position = None if (ends_at_home and last) else (robot_name, *angles[i])
        return True

    def _jog(self, comms, next_move, angles, robot_name):
        last_move = time.monotonic()
        while self._may_continue():
            move = next_move(*angles)
            if move:
                command, angles = move
                comms.send_steps(*command, timeout=command[2] / 1000 + self.ACK_MARGIN_S)
                with self._lock:
                    self._position = (robot_name, *angles)
                last_move = time.monotonic()
            elif time.monotonic() - last_move > self.JOG_IDLE_S:
                return True
            else:
                time.sleep(0.01)
        return False

    def _oscillate(self, comms, steps, steps_per_sec, accel, cycles):
        # A turn of 0 steps is answered at once, so missing or old firmware shows up before any motion.
        try:
            comms.turn(0, 0, steps_per_sec, accel, timeout=self.ACK_MARGIN_S)
        except CommsTimeout:
            raise CommsError("The board didn't answer the gearbox test. Check that firmware/plotter/plotter.ino "
                             "is uploaded and up to date.")
        steps1, steps2 = steps
        timeout = turn_seconds(max(abs(steps1), abs(steps2)), steps_per_sec, accel) * 1.1 + self.ACK_MARGIN_S
        for i in range(2 * cycles):
            if not self._may_continue():
                break
            sign = -1 if i % 2 else 1
            comms.turn(sign * steps1, sign * steps2, steps_per_sec, accel, timeout, self._stop.is_set)
            if self._stop.is_set():
                break
            self._set(index=i + 1)
        comms.release(timeout=self.ACK_MARGIN_S)
        return not self._stop.is_set()

    def _do_tasks(self, comms, tasks):
        for i, task in enumerate(tasks):
            task()
            self._set(index=i + 1)
        return True
