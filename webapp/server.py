"""FastAPI backend for the whiteboard-bot web UI.

Started by app.py or desktop.py. The web app is the only front end and opens on the
robot setup. Setup pages: the Spooler's geometry (/setup), uploading the
Arduino firmware (/firmware), a gearbox test (/gearbox) and setting the marker's
zero (/zero). Draw pages, one per step:

1. Trajectory generator (/generator): load a DXF, order its pieces (auto, or manual
   with cuts and flips) and save the ordered path as a trajectory, kept in
   the DXF's own units so any robot can draw it at its own size.
2. Robot preview (/preview): pick a saved trajectory (or import a points
   file). The path is fitted to the robot's drawable area and turned
   into steps1/steps2/interval commands, previewed with the moving linkage.
   Nothing is sent to a robot from here.
3. Live (/live): the only place a trajectory is sent to the robot, over USB
   serial (or the simulated port), with run controls and the marker's position.

The pages only use the Spooler. The API can also plan and run the other robots
in pipeline.ROBOTS, by name.

Drawings being ordered live in memory (a single local user is the expected
setup); saved trajectories are JSON files in TRAJECTORY_DIR.
"""

import glob
import math
import os
import threading
import time
import uuid
from collections import OrderedDict
from dataclasses import asdict
from typing import Literal

from fastapi import FastAPI, File, Form, HTTPException, UploadFile
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from serial.tools import list_ports as serial_list_ports

from Constants import Constants as c
from comms.SerialComms import SerialComms
from comms.SimulatedComms import SimulatedComms
from core import firmware, gearbox, pipeline, robot_setup
from core import trajectory_store as store
from core.runner import ACTIVE_STATES, RobotRunner, RunnerBusy
from paths import ManualOrder as manual_order
from paths import PathOrdering as path_ordering
from robots.Spooler import SetupError, Spooler, SpoolerSetup

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
TRAJECTORY_DIR = c.TRAJECTORY_FOLDER
SETUP_FILE = c.SETUP_FILE
MAX_UPLOAD_BYTES = 20 * 1024 * 1024
MAX_DRAWINGS = 16

# Cap on points sent for piece outlines (display only; never affects what is
# saved or drawn). Dense DXFs sample to hundreds of thousands of points.
MAX_DISPLAY_POINTS = 20000

app = FastAPI(title="Whiteboard Bots")


def _code_stamp():
    """Changes whenever the app's Python code does."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    files = [f for pattern in ("*.py", "[!.]*/*.py") for f in glob.glob(os.path.join(root, pattern))
             if os.sep + "tests" + os.sep not in f]
    return sorted((f, os.path.getmtime(f)) for f in files)


STARTED_WITH = _code_stamp()


@app.get("/api/outdated")
def outdated():
    """Whether the code changed since the app started. The pages are read from
    disk each time, so they could then be newer than the running server."""
    return {"outdated": _code_stamp() != STARTED_WITH}


@app.middleware("http")
async def always_revalidate(request, call_next):
    """Browsers must check for newer pages and scripts, so an update never
    runs half old, half new files."""
    response = await call_next(request)
    response.headers.setdefault("Cache-Control", "no-cache")
    return response


# User-facing errors raised below the HTTP layer, mapped to status codes once
# here instead of in a try/except around every call.
def _error_handler(status, message=None):
    def handle(_request, exc):
        return JSONResponse({"detail": message or str(exc)}, status_code=status)
    return handle


app.add_exception_handler(pipeline.PipelineError, _error_handler(400))
app.add_exception_handler(manual_order.ManualOrderError, _error_handler(400))
app.add_exception_handler(store.TrajectoryNotFound, _error_handler(404, "Trajectory not found."))
app.add_exception_handler(gearbox.GearboxError, _error_handler(400))
app.add_exception_handler(SetupError, _error_handler(400))
app.add_exception_handler(RunnerBusy, _error_handler(409))


def _stride(total_points):
    return max(1, -(-total_points // MAX_DISPLAY_POINTS))  # ceil


def _round_pts(points, nd=4):
    return [[round(float(x), nd), round(float(y), nd)] for x, y in points]


async def _read_upload(file):
    data = await file.read(MAX_UPLOAD_BYTES + 1)
    if len(data) > MAX_UPLOAD_BYTES:
        raise pipeline.PipelineError("File is larger than 20 MB.")
    return data


def _name(requested, default):
    return (requested or "").strip()[:80] or default


def _display(points, stride):
    """Uniformly decimate a piece for display, always keeping both ends."""
    if stride > 1:
        points = points[::stride] + ([points[-1]] if (len(points) - 1) % stride else [])
    return _round_pts(points)


# ---------------------------------------------------------------------------
# 1. Trajectory generator: drawings in DXF units
# ---------------------------------------------------------------------------

class Drawing:
    def __init__(self, source, counts, geometries):
        self.id = uuid.uuid4().hex[:12]
        self.source = source
        self.counts = counts
        self.geometries = geometries          # DXF units, original entity order
        self.bounds = pipeline.bounds(geometries)
        self.start = pipeline.drawing_start(geometries)
        self.stride = _stride(sum(len(g) for g in geometries))
        self.manual = None                    # ManualOrderState, created on demand
        self.lock = threading.Lock()


DRAWINGS = OrderedDict()
DRAWINGS_LOCK = threading.Lock()


def _store_drawing(drawing):
    with DRAWINGS_LOCK:
        DRAWINGS[drawing.id] = drawing
        while len(DRAWINGS) > MAX_DRAWINGS:
            DRAWINGS.popitem(last=False)


def _get_drawing(drawing_id):
    with DRAWINGS_LOCK:
        drawing = DRAWINGS.get(drawing_id)
        if drawing:
            DRAWINGS.move_to_end(drawing_id)
    if drawing is None:
        raise HTTPException(404, "Drawing not found. It may have expired; load it again.")
    return drawing


@app.get("/api/samples")
def list_samples():
    if not os.path.isdir(c.DXF_FOLDER):
        return []
    return sorted(f for f in os.listdir(c.DXF_FOLDER) if f.lower().endswith(".dxf"))


@app.post("/api/drawings")
async def create_drawing(sample: str | None = Form(None), file: UploadFile | None = File(None)):
    """Upload a DXF (or name a bundled sample) and extract its pieces."""
    if file is not None:
        data = await _read_upload(file)
        source = os.path.splitext(os.path.basename(file.filename or "upload"))[0]
    elif sample:
        # basename() keeps the lookup inside DXF_FOLDER.
        safe = os.path.basename(sample)
        path = os.path.join(c.DXF_FOLDER, safe)
        if not os.path.isfile(path):
            raise pipeline.PipelineError(f"Sample '{safe}' not found.")
        source = os.path.splitext(safe)[0]
        with open(path, "rb") as f:
            data = f.read()
    else:
        raise pipeline.PipelineError("Upload a DXF file or choose a sample.")
    geometries, counts = pipeline.extract(pipeline.read_dxf(data))

    drawing = Drawing(source, counts, geometries)
    _store_drawing(drawing)
    return {
        "drawing": drawing.id,
        "source": source,
        "counts": counts,
        "bounds": drawing.bounds,
        "start": list(drawing.start),
        "piece_count": len(geometries),
        "total_points": sum(len(g) for g in geometries),
    }


class OrderRequest(BaseModel):
    mode: Literal["auto", "manual"] = "auto"


def _ordered(drawing, mode):
    with drawing.lock:
        if mode == "manual":
            if drawing.manual is None or not drawing.manual.is_complete:
                raise HTTPException(400, "Place every piece before using the manual order.")
            return drawing.manual.ordered_path()
    return pipeline.auto_order(drawing.geometries)


@app.post("/api/drawings/{drawing_id}/order")
def order(drawing_id: str, req: OrderRequest):
    """The ordered pieces (display-decimated) for previewing an order."""
    drawing = _get_drawing(drawing_id)
    return {"mode": req.mode, "pieces": [_display(p, drawing.stride) for p in _ordered(drawing, req.mode)]}


class ManualAction(BaseModel):
    action: Literal["place", "cut", "flip", "undo", "reset", "autofinish"]
    piece: int | None = None
    reverse: bool = False
    point: tuple[float, float] | None = None


def _manual_state(drawing, include_pieces=None):
    """include_pieces: None = every live piece, else an iterable of ids."""
    st = drawing.manual
    ids = st.all_pieces.keys() if include_pieces is None else include_pieces
    return {
        "pool": sorted(st.pool_ids),
        "placed": [[pid, rev] for pid, rev in st.placed_order],
        "complete": st.is_complete,
        "can_undo": bool(st.history),
        "pen": list(st.pen_position(drawing.start)),
        "pieces": {str(pid): _display(st.all_pieces[pid], drawing.stride) for pid in ids},
        "roots": {str(pid): st.root_of[pid] for pid in ids},
        "cuttable": [pid for pid in st.pool_ids if manual_order.cuttable(st.all_pieces[pid])],
    }


@app.get("/api/drawings/{drawing_id}/manual")
def manual_get(drawing_id: str):
    drawing = _get_drawing(drawing_id)
    with drawing.lock:
        drawing.manual = drawing.manual or manual_order.ManualOrderState(drawing.geometries)
        return _manual_state(drawing)


@app.post("/api/drawings/{drawing_id}/manual")
def manual_act(drawing_id: str, act: ManualAction):
    drawing = _get_drawing(drawing_id)
    with drawing.lock:
        st = drawing.manual = drawing.manual or manual_order.ManualOrderState(drawing.geometries)
        new_ids = []
        if act.action == "place":
            st.place(_need(act.piece, "piece"), act.reverse)
        elif act.action == "flip":
            st.flip(_need(act.piece, "piece"))
        elif act.action == "cut":
            point = _need(act.point, "point")
            new_ids = list(st.cut_at_point(_need(act.piece, "piece"), point))
        elif act.action == "undo":
            st.undo()
        elif act.action == "reset":
            drawing.manual = manual_order.ManualOrderState(drawing.geometries)
            return _manual_state(drawing)
        elif act.action == "autofinish":
            pool = sorted(st.pool_ids)
            seq = path_ordering.tsp_order_indices(
                st.pen_position(drawing.start), [st.all_pieces[pid] for pid in pool])
            st.place_many([(pool[i], rev) for i, rev in seq])
        return _manual_state(drawing, include_pieces=new_ids)


def _need(value, name):
    if value is None:
        raise HTTPException(422, f"'{name}' is required for this action.")
    return value


# ---------------------------------------------------------------------------
# Saved trajectories
# ---------------------------------------------------------------------------

class SaveRequest(BaseModel):
    drawing: str
    mode: Literal["auto", "manual"] = "auto"
    name: str | None = None


@app.post("/api/trajectories")
def save_trajectory(req: SaveRequest):
    drawing = _get_drawing(req.drawing)
    pieces = _ordered(drawing, req.mode)
    name = _name(req.name, f"{drawing.source} ({req.mode})")
    return store.save(TRAJECTORY_DIR, name=name, source=drawing.source, mode=req.mode,
                      pieces=pieces, bounds=drawing.bounds)


@app.post("/api/trajectories/import")
async def import_trajectory(file: UploadFile = File(...), name: str | None = Form(None)):
    """Save an uploaded points file (see pipeline.parse_points) as a trajectory."""
    data = await _read_upload(file)
    pieces = pipeline.parse_points(data.decode("utf-8", errors="replace"))
    source = os.path.splitext(os.path.basename(file.filename or "points"))[0]
    return store.save(TRAJECTORY_DIR, name=_name(name, f"{source} (imported)"), source=source, mode="imported",
                      pieces=pieces, bounds=pipeline.bounds(pieces))


@app.get("/api/trajectories")
def list_trajectories():
    return store.list_meta(TRAJECTORY_DIR)


@app.delete("/api/trajectories/{tid}")
def delete_trajectory(tid: str):
    store.delete(TRAJECTORY_DIR, tid)
    return {"deleted": tid}


# ---------------------------------------------------------------------------
# 2. Robot preview: fit a trajectory to a robot and compute its commands
# ---------------------------------------------------------------------------

def _robot(name):
    return pipeline.make_robot(name, robot_setup.load(SETUP_FILE))


def _board(bot):
    return {"width": bot.DRAWABLE_WIDTH, "height": bot.DRAWABLE_HEIGHT, "start": list(bot.START_XY),
            "robot": pipeline.robot_geometry(bot)}


def _setup_view(setup):
    bot = Spooler(setup)
    problems, bad_corners = bot.problems()
    return {"setup": asdict(setup), "idler_distance": setup.idler_distance,
            "mount_distance": setup.mount_distance, "full_ratio": setup.full_ratio, "tick_ratio": setup.tick_ratio,
            "problems": problems, "bad_corners": bad_corners, "board": _board(bot)}


@app.get("/api/setup")
def get_setup():
    return _setup_view(robot_setup.load(SETUP_FILE))


@app.get("/api/setup/defaults")
def default_setup():
    return _setup_view(SpoolerSetup())


@app.post("/api/setup/check")
def check_setup(setup: SpoolerSetup):
    """What a setup would look like, without saving it."""
    return _setup_view(setup)


@app.put("/api/setup")
def save_setup(setup: SpoolerSetup):
    # The runner's record of where the pen is only holds for the geometry it
    # was made with.
    run = RUNNER.status()
    if run["state"] in ACTIVE_STATES or not run["at_home"]:
        raise HTTPException(409, "The robot is running or its pen isn't at home. Finish the run and return the pen "
                                 "home (on the Live or Set zero page) before changing the setup.")
    robot_setup.save(SETUP_FILE, setup)
    return _setup_view(setup)


class PlanRequest(BaseModel):
    robot: str = Spooler.name
    points: int | None = None


def _plan(tid, robot_name, points):
    """Returns (meta, robot, plan)."""
    meta, pieces = store.load(TRAJECTORY_DIR, tid)
    bot = _robot(robot_name)
    return meta, bot, pipeline.plan(bot, pieces, points)


@app.post("/api/trajectories/{tid}/plan")
def plan_trajectory(tid: str, req: PlanRequest):
    meta, bot, p = _plan(tid, req.robot, req.points)
    stride = _stride(p["total_points"])
    poses, pose_stride = pipeline.trajectory_poses(bot, p["trajectory"])
    return {
        "trajectory": meta,
        "robot": bot.name,
        "board": _board(bot),
        "total_points": p["total_points"],
        "pieces": [_display(g, stride) for g in p["fitted"]],
        "path": _round_pts(p["path"]),
        "unreachable": p["unreachable"],
        "rows": [
            [round(x, 3), round(y, 3), round(t1, 3), round(t2, 3), s1, s2, iv]
            for (x, y, t1, t2), (s1, s2, iv) in zip(p["trajectory"], p["commands"])
        ],
        "duration_ms": sum(cmd[2] for cmd in p["commands"]),
        "poses": poses,
        "pose_stride": pose_stride,
    }


# ---------------------------------------------------------------------------
# Sending to the robot
# ---------------------------------------------------------------------------

SIMULATED_PORT = "simulated"
RUNNER = RobotRunner()


def _open_comms(port, **options):
    if port == SIMULATED_PORT:
        return SimulatedComms
    return lambda: SerialComms(port, c.SERIAL_BAUD, **options)


@app.get("/api/ports")
def list_ports():
    """USB serial devices (legacy /dev/ttyS* entries without hardware info
    are hidden), plus a simulated port for trying the flow without a robot."""
    found = [
        {"device": p.device, "description": p.description if p.description != "n/a" else p.device}
        for p in sorted(serial_list_ports.comports(), key=lambda p: p.device)
        if p.hwid and p.hwid != "n/a"
    ]
    return found + [{"device": SIMULATED_PORT, "description": "Simulated (no robot)"}]


class PortRequest(BaseModel):
    port: str


class RunRequest(PortRequest):
    trajectory: str
    robot: str = Spooler.name
    points: int | None = None


@app.get("/api/run")
def run_status():
    return RUNNER.status()


@app.get("/api/run/position")
def run_position():
    """The board with the marker where the last acknowledged move left it (home
    when nothing has moved it since zero was set)."""
    position = RUNNER.position()
    bot = _robot(position[0] if position else Spooler.name)
    board = _board(bot)
    return {"board": board, "pose": pipeline.link_pose(bot, *position[1:]) if position else board["robot"]["home"]}


def _run_plan(req, kind):
    """(robot, commands, angles after each, meta) for a run of a saved trajectory."""
    meta, bot, p = _plan(req.trajectory, req.robot, req.points)
    if p["unreachable"]:
        raise HTTPException(400, f"{len(p['unreachable'])} point(s) are outside {bot.name}'s reach.")
    return bot, p["commands"], [(t1, t2) for _, _, t1, t2 in p["trajectory"]], {
        "kind": kind, "trajectory": meta["id"], "name": meta["name"], "robot": bot.name, "points": req.points, "port": req.port}


NOT_HOME = "The pen isn't at home. Return it home or confirm it's there first."


@app.post("/api/run")
def run_start(req: RunRequest):
    """Draw from home, or from the first point after "Move to start"."""
    bot, commands, angles, meta = _run_plan(req, "draw")
    last, position = RUNNER.status(), RUNNER.position()
    if position:
        moved_to_start = last["state"] == "done" and last["meta"].get("kind") == "start" and last["meta"]["trajectory"] == meta["trajectory"]
        if not moved_to_start or position[0] != bot.name or math.dist(position[1:], angles[0]) > 1e-6:
            raise HTTPException(409, NOT_HOME)
        commands, angles = commands[1:], angles[1:]   # the first move only goes from home to the first point
    RUNNER.start(commands, angles, _open_comms(req.port), bot.name, meta)
    return RUNNER.status()


@app.post("/api/run/to-start")
def run_to_start(req: RunRequest):
    """Move from home to the drawing's first point and wait there, so the cap
    can be on for that move and no line is drawn."""
    if not RUNNER.status()["at_home"]:
        raise HTTPException(409, NOT_HOME)
    bot, commands, angles, meta = _run_plan(req, "start")
    RUNNER.start(commands[:1], angles[:1], _open_comms(req.port), bot.name, meta)
    return RUNNER.status()


@app.post("/api/run/pause")
def run_pause():
    RUNNER.pause()
    return RUNNER.status()


@app.post("/api/run/resume")
def run_resume():
    RUNNER.resume()
    return RUNNER.status()


@app.post("/api/run/stop")
def run_stop():
    RUNNER.stop()
    return RUNNER.status()


@app.post("/api/run/home")
def run_home(req: PortRequest):
    """Move from the last recorded position straight back to home. The pen
    can't lift, so this draws a line on the board."""
    _end_jog()
    pos = RUNNER.position()
    if pos is None:
        raise HTTPException(400, "The pen is already at home.")
    robot_name, t1, t2 = pos
    bot = _robot(robot_name)
    home = bot.ik(*bot.START_XY)
    command = bot.calc_steps(t1, t2, *home)
    RUNNER.start([command], [home], _open_comms(req.port), robot_name,
                 {"kind": "home", "robot": robot_name, "port": req.port}, ends_at_home=True)
    return RUNNER.status()


class JogRequest(PortRequest):
    """Which way each spool should be turning, seen from the front: 1 is
    clockwise, -1 counterclockwise, 0 still."""
    left: int = Field(ge=-1, le=1)
    right: int = Field(ge=-1, le=1)
    rpm: float = Field(10, gt=0)  # speed of the spool
    press: bool = False  # a key just went down, rather than still being held
    kind: Literal["jog", "manual"] = "jog"  # to find zero, or to draw by hand from a known zero


class JogKeys:
    """The jog keys being held. The page repeats them while they're down, so
    the motors stop soon after it goes quiet."""

    HELD_S = 0.6
    MOVE_S = 0.1  # length of each move, so how soon letting go takes effect

    def __init__(self):
        self._lock = threading.Lock()
        self.clear()

    def clear(self):
        with self._lock:
            self._held = self._tap = None
            self._until = 0.0

    def hold(self, left, right, rpm, press):
        with self._lock:
            self._held = (left, right, rpm) if left or right else None
            self._until = time.monotonic() + self.HELD_S
            if press:
                self._tap = self._held  # even the quickest tap makes one move

    def next_move(self, bot, t1, t2, on_board=False):
        """(command, angles after it), or None when no key is down. on_board:
        a spool that would take the pen off the whiteboard holds still."""
        with self._lock:
            held = self._tap or (self._held if time.monotonic() < self._until else None)
            self._tap = None
        if not held:
            return None
        left, right, rpm = held
        turn = rpm * 360 / 60 * self.MOVE_S
        # String leaves each spool's outer side, so clockwise winds the left one in and lets the right one out.
        n1, n2 = t1 - left * turn, t2 + right * turn
        if on_board:
            now = bot.off_board(t1, t2)   # already off it: only moves that bring it back
            n1, n2 = next(((a, b) for a, b in ((n1, n2), (n1, t2), (t1, n2))
                           if (a, b) != (t1, t2) and (not (off := bot.off_board(a, b)) or off < now)), (t1, t2))
            if (n1, n2) == (t1, t2):
                return None
        steps1, steps2, _ = bot.calc_steps(t1, t2, n1, n2)
        return (steps1, steps2, round(self.MOVE_S * 1000)), (n1, n2)


JOG_KEYS = JogKeys()


def _jogging(run):
    return run["state"] in ACTIVE_STATES and run["meta"].get("kind") in ("jog", "manual")


def _end_jog():
    """Closes a jog that is still connected, waiting for another key."""
    if _jogging(RUNNER.status()):
        JOG_KEYS.clear()
        RUNNER.stop()
        RUNNER.wait(5)


@app.post("/api/run/jog")
def run_jog(req: JogRequest):
    """Turn the Spooler's spools while keys are held. The first press connects; the connection then stays open for a while."""
    limit = robot_setup.load(SETUP_FILE).max_speed
    if req.rpm > limit:
        raise HTTPException(400, f"Jog speed is too fast for the Uno: the limit is {math.floor(limit * 10) / 10} RPM.")
    run = RUNNER.status()
    if _jogging(run) and (run["meta"]["port"], run["meta"]["kind"]) == (req.port, req.kind):
        JOG_KEYS.hold(req.left, req.right, req.rpm, req.press)
    elif req.press:  # a key that is only still held never starts a new jog, e.g. after an error
        bot = _robot(Spooler.name)
        robot_name, *angles = RUNNER.position() or (bot.name, *bot.ik(*bot.START_XY))
        if robot_name != bot.name:
            raise HTTPException(409, f"The {robot_name} isn't at home. Return it home on the Live page before jogging the Spooler.")
        RUNNER.start_jog(lambda t1, t2: JOG_KEYS.next_move(bot, t1, t2, on_board=req.kind == "manual"), angles, _open_comms(req.port), bot.name,
                         {"kind": req.kind, "name": "Manual mode" if req.kind == "manual" else "Jog", "robot": bot.name, "port": req.port})
        JOG_KEYS.clear()
        JOG_KEYS.hold(req.left, req.right, req.rpm, True)
    return RUNNER.status()


@app.post("/api/run/mark-home")
def run_mark_home():
    _end_jog()
    RUNNER.mark_home()
    return RUNNER.status()


class GearboxRequest(PortRequest):
    spool_revs: float = Field(20, gt=0, le=200)
    spool_rpm: float = Field(20, gt=0)
    motors: Literal["1", "2", "both"] = "1"
    cycles: int = Field(5, ge=1, le=1000)


@app.post("/api/gearbox")
def gearbox_start(req: GearboxRequest):
    """Spin one or both spools forward and back. Pause and stop use /api/run/*."""
    setup = robot_setup.load(SETUP_FILE)
    steps, speed, accel = gearbox.oscillation(req.spool_revs, req.spool_rpm, setup.microsteps, setup.spool_ratio)
    both = [steps if req.motors in (motor, "both") else 0 for motor in ("1", "2")]
    RUNNER.start_oscillation(both, speed, accel, req.cycles, _open_comms(req.port, read_timeout=0.1),
                             {"kind": "gearbox", "name": "Gearbox test", "robot": Spooler.name, "port": req.port})
    if req.port != SIMULATED_PORT:
        RUNNER.forget_home()
    return RUNNER.status()


class FirmwareRequest(PortRequest):
    board: Literal["uno", "mega"] = "uno"


@app.post("/api/firmware")
def firmware_start(req: FirmwareRequest):
    """Build the Arduino firmware and upload it (the simulated port only builds)."""
    tasks = [lambda: firmware.build(req.board)]
    if req.port != SIMULATED_PORT:
        tasks.append(lambda: firmware.upload(req.board, req.port))
    RUNNER.start_tasks(tasks, {"kind": "firmware", "name": "Upload firmware", "robot": Spooler.name, "port": req.port})
    if req.port != SIMULATED_PORT:
        RUNNER.forget_home()
    return RUNNER.status()


# ---------------------------------------------------------------------------
# Pages
# ---------------------------------------------------------------------------

@app.get("/")
def first_page():
    return RedirectResponse("/setup")


@app.get("/generator")
def generator_page():
    return FileResponse(os.path.join(STATIC_DIR, "generator.html"))


@app.get("/preview")
def preview_page():
    return FileResponse(os.path.join(STATIC_DIR, "preview.html"))


@app.get("/live")
def live_page():
    return FileResponse(os.path.join(STATIC_DIR, "live.html"))


@app.get("/manual")
def manual_page():
    return FileResponse(os.path.join(STATIC_DIR, "manual.html"))


@app.get("/setup")
def setup_page():
    return FileResponse(os.path.join(STATIC_DIR, "setup.html"))


@app.get("/zero")
def zero_page():
    return FileResponse(os.path.join(STATIC_DIR, "zero.html"))


@app.get("/firmware")
def firmware_page():
    return FileResponse(os.path.join(STATIC_DIR, "firmware.html"))


@app.get("/gearbox")
def gearbox_page():
    return FileResponse(os.path.join(STATIC_DIR, "gearbox.html"))


app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")
