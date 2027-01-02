import os
import time

import pytest

pytest.importorskip("fastapi")
from fastapi.testclient import TestClient  # noqa: E402

from Constants import Constants as c  # noqa: E402
from robots.Spooler import Spooler
from webapp import server  # noqa: E402

client = TestClient(server.app)


@pytest.fixture(autouse=True)
def trajectory_dir(tmp_path, monkeypatch):
    """Saved trajectories go to a temp folder, never the real one."""
    monkeypatch.setattr(server, "TRAJECTORY_DIR", str(tmp_path))
    return tmp_path


def _drawing(sample="box.dxf"):
    res = client.post("/api/drawings", data={"sample": sample})
    assert res.status_code == 200, res.text
    return res.json()


def _act(drawing_id, **body):
    return client.post(f"/api/drawings/{drawing_id}/manual", json=body)


def _save(drawing_id, mode="auto", name=None):
    res = client.post("/api/trajectories", json={"drawing": drawing_id, "mode": mode, "name": name})
    assert res.status_code == 200, res.text
    return res.json()


def _plan(tid, robot="Spooler", points=None):
    return client.post(f"/api/trajectories/{tid}/plan", json={"robot": robot, "points": points})


def test_pages_served():
    assert client.get("/").url.path == "/setup"
    assert "Trajectory Generator" in client.get("/generator").text
    assert "Set zero here" in client.get("/zero").text
    assert "Manual mode" in client.get("/manual").text
    assert "Robot Preview" in client.get("/preview").text
    live = client.get("/live").text
    assert "Start drawing" in live
    assert "Start drawing" not in client.get("/preview").text


def test_browsers_revalidate_pages_and_scripts():
    for url in ("/setup", "/static/common.js"):
        assert client.get(url).headers["cache-control"] == "no-cache"


def test_pages_only_use_the_spooler():
    for page in ("setup", "firmware", "gearbox", "zero", "generator", "preview", "live"):
        html = client.get(f"/{page}").text
        assert 'id="robot"' not in html and "FiveBar" not in html and "TwoLink" not in html
    tid = _save(_drawing()["drawing"])["id"]
    assert client.post(f"/api/trajectories/{tid}/plan", json={"points": 20}).json()["robot"] == "Spooler"


def test_position_follows_the_last_confirmed_move(monkeypatch):
    server.RUNNER.mark_home()
    view = client.get("/api/run/position").json()
    assert view["pose"] == view["board"]["robot"]["home"]
    bot = server.Spooler()
    monkeypatch.setattr(server.RUNNER, "_position", ("Spooler", *bot.ik(12, 7)))
    assert client.get("/api/run/position").json()["pose"][:2] == pytest.approx([12, 7], abs=1e-3)


def test_samples_listed():
    assert "box.dxf" in client.get("/api/samples").json()


def test_drawing_is_kept_in_dxf_units():
    d = _drawing("gompei.dxf")
    x0, y0, x1, y1 = d["bounds"]
    assert d["start"] == [x0, y0]
    # gompei.dxf is far larger than any robot board: nothing was rescaled.
    assert max(x1 - x0, y1 - y0) > 20
    pieces = client.post(f"/api/drawings/{d['drawing']}/order", json={"mode": "auto"}).json()["pieces"]
    assert len(pieces) == d["piece_count"]
    # The order begins at the piece end nearest the start corner.
    gap = lambda p: ((p[0] - d["start"][0]) ** 2 + (p[1] - d["start"][1]) ** 2) ** 0.5
    assert gap(pieces[0][0]) <= min(gap(e) for p in pieces for e in (p[0], p[-1])) + 1e-3


def test_uploaded_file_creates_drawing():
    with open(os.path.join(c.DXF_FOLDER, "box.dxf"), "rb") as f:
        res = client.post("/api/drawings", files={"file": ("box.dxf", f, "application/dxf")})
    assert res.status_code == 200, res.text
    assert res.json()["source"] == "box" and res.json()["piece_count"] == 4


def test_create_drawing_rejects_bad_input():
    assert client.post("/api/drawings").status_code == 400
    assert client.post("/api/drawings", data={"sample": "../Constants.py"}).status_code == 400
    res = client.post("/api/drawings", files={"file": ("x.dxf", b"garbage", "application/dxf")})
    assert res.status_code == 400


def test_unknown_ids_are_404():
    assert client.get("/api/drawings/doesnotexist/manual").status_code == 404
    assert _plan("0123456789ab").status_code == 404
    assert _plan("../../etc").status_code == 404
    assert client.delete("/api/trajectories/0123456789ab").status_code == 404


def test_save_once_then_plan_on_every_robot(trajectory_dir):
    d = _drawing("gompei.dxf")
    meta = _save(d["drawing"], name="Gompei auto")
    assert meta["name"] == "Gompei auto" and meta["mode"] == "auto"
    assert meta["point_count"] == d["total_points"]
    assert (trajectory_dir / f"{meta['id']}.json").is_file()
    assert [t["id"] for t in client.get("/api/trajectories").json()] == [meta["id"]]

    for robot in ("FiveBar", "Spooler", "TwoLink"):
        res = _plan(meta["id"], robot, 300)
        assert res.status_code == 200, res.text
        body = res.json()
        assert body["robot"] == robot and body["trajectory"]["id"] == meta["id"]
        assert len(body["path"]) == len(body["rows"]) == 300 and body["unreachable"] == []
        # Fitted onto this robot's board.
        xs, ys = [p[0] for p in body["path"]], [p[1] for p in body["path"]]
        assert min(xs) >= -1e-3 and max(xs) <= body["board"]["width"] + 1e-3
        assert min(ys) >= -1e-3 and max(ys) <= body["board"]["height"] + 1e-3
        # Linkage poses for the preview, one per move.
        assert body["pose_stride"] == 1 and len(body["poses"]) == 300
        assert body["poses"][-1][:2] == pytest.approx(body["path"][-1], abs=1e-2)


def test_default_name_and_delete():
    meta = _save(_drawing()["drawing"])
    assert meta["name"] == "box (auto)"
    assert client.delete(f"/api/trajectories/{meta['id']}").status_code == 200
    assert client.get("/api/trajectories").json() == []


def test_manual_order_cut_place_and_save():
    d = _drawing()
    did = d["drawing"]
    state = client.get(f"/api/drawings/{did}/manual").json()
    assert sorted(state["pool"]) == [0, 1, 2, 3] and state["pen"] == d["start"]

    # Can't save a manual order until everything is placed.
    res = client.post("/api/trajectories", json={"drawing": did, "mode": "manual"})
    assert res.status_code == 400

    # Cut piece 0 at its midpoint -> two new pieces, sent back to the client.
    pts = state["pieces"]["0"]
    mid = pts[len(pts) // 2]
    state = _act(did, action="cut", piece=0, point=mid).json()
    assert 0 not in state["pool"] and len(state["pool"]) == 5
    assert set(state["pieces"]) == {"4", "5"}

    state = _act(did, action="place", piece=5, reverse=True).json()
    assert state["placed"] == [[5, True]]
    # Reversed second half ends where the first half was cut.
    assert state["pen"] == pytest.approx(pts[len(pts) // 2 + 1], abs=1e-3)
    assert _act(did, action="place", piece=5).status_code == 400  # already placed

    # Flip reverses a placed piece's direction (and is undoable).
    state = _act(did, action="flip", piece=5).json()
    assert state["placed"] == [[5, False]]
    assert _act(did, action="flip", piece=1).status_code == 400   # not placed yet
    state = _act(did, action="undo").json()
    assert state["placed"] == [[5, True]]

    state = _act(did, action="autofinish").json()
    assert state["complete"] and state["pool"] == []
    state = _act(did, action="undo").json()          # auto-finish undoes as one step
    assert state["placed"] == [[5, True]]
    _act(did, action="autofinish")

    meta = _save(did, mode="manual")
    assert meta["mode"] == "manual" and meta["piece_count"] == 5
    body = _plan(meta["id"], "TwoLink", 200).json()
    assert len(body["pieces"]) == 5 and len(body["rows"]) == 200

    state = _act(did, action="reset").json()
    assert sorted(state["pool"]) == [0, 1, 2, 3] and state["placed"] == []


def test_manual_errors_are_400():
    did = _drawing()["drawing"]
    assert _act(did, action="undo").status_code == 400          # nothing to undo
    assert _act(did, action="place", piece=99).status_code == 400
    assert _act(did, action="cut", piece=0).status_code == 422  # missing point


def test_import_points_then_plan():
    text = "x,y\n0,0\n10,0\n10,5\n\n2,2\n4,3\n"
    res = client.post("/api/trajectories/import", files={"file": ("square.csv", text, "text/csv")})
    assert res.status_code == 200, res.text
    meta = res.json()
    assert meta["name"] == "square (imported)" and meta["mode"] == "imported"
    assert meta["piece_count"] == 2 and meta["point_count"] == 5
    body = _plan(meta["id"], "FiveBar").json()
    assert len(body["rows"]) == 5 and body["unreachable"] == []

    res = client.post("/api/trajectories/import", files={"file": ("x.txt", "nothing here", "text/plain")})
    assert res.status_code == 400


def test_plan_rejects_unknown_robot():
    meta = _save(_drawing()["drawing"])
    assert _plan(meta["id"], "Nope").status_code == 400


def _wait_run(states, timeout=10):
    deadline = time.time() + timeout
    while time.time() < deadline:
        s = client.get("/api/run").json()
        if s["state"] in states:
            return s
        time.sleep(0.05)
    raise AssertionError(client.get("/api/run").json())


def test_ports_always_include_simulated():
    assert {"device": "simulated", "description": "Simulated (no robot)"} in client.get("/api/ports").json()


def test_simulated_run_stop_then_home_gate():
    server.RUNNER.mark_home()
    tid = _save(_drawing()["drawing"])["id"]
    run = {"trajectory": tid, "robot": "TwoLink", "points": 40, "port": "simulated"}

    res = client.post("/api/run", json=run)
    assert res.status_code == 200, res.text
    s = res.json()
    assert s["total"] == 40 and s["meta"]["trajectory"] == tid and s["meta"]["robot"] == "TwoLink"
    _wait_run({"running"})
    # A second start while running is refused.
    assert client.post("/api/run", json=run).status_code == 409

    client.post("/api/run/stop")
    s = _wait_run({"stopped", "done"})
    if s["state"] == "stopped":
        assert not s["at_home"]
        # Can't start a new drawing until the pen is home.
        assert client.post("/api/run", json=run).status_code == 409
        assert client.post("/api/run/home", json={"port": "simulated"}).status_code == 200
        s = _wait_run({"done"})
        assert s["at_home"] and s["meta"]["kind"] == "home"
    assert client.post("/api/run/home", json={"port": "simulated"}).status_code == 400


def test_move_to_start_then_draw_without_the_first_line():
    server.RUNNER.mark_home()
    tid = _save(_drawing()["drawing"])["id"]
    run = {"trajectory": tid, "points": 20, "port": "simulated"}
    plan = client.post(f"/api/trajectories/{tid}/plan", json={"points": 20}).json()
    try:
        s = client.post("/api/run/to-start", json=run).json()
        assert s["total"] == 1 and s["meta"]["kind"] == "start" and s["meta"]["trajectory"] == tid
        s = _wait_run({"done"}, 30)
        assert not s["at_home"]
        assert server.RUNNER.position()[1:] == pytest.approx(plan["rows"][0][2:4], abs=1e-3)
        assert client.post("/api/run/to-start", json=run).status_code == 409
        # Drawing carries on from there, without the move from home.
        assert client.post("/api/run", json=run).json()["total"] == 19
        client.post("/api/run/stop")
        server.RUNNER.wait(30)
        # Anywhere else, it has to go home first.
        assert client.post("/api/run", json=run).status_code == 409
    finally:
        client.post("/api/run/stop")
        server.RUNNER.wait(30)
        server.RUNNER.mark_home()


def test_run_unknown_trajectory_is_404():
    server.RUNNER.mark_home()
    res = client.post("/api/run", json={"trajectory": "0123456789ab", "robot": "TwoLink", "port": "simulated"})
    assert res.status_code == 404


@pytest.fixture
def jog():
    """Sends held jog keys: jog(left, right, **more)."""
    server.RUNNER.mark_home()
    yield lambda left, right, **more: client.post("/api/run/jog", json={"port": "simulated", "left": left, "right": right, **more})
    server.RUNNER.stop()
    server.RUNNER.wait(5)
    server.RUNNER.mark_home()


def _jogged():
    """Motor angles once the spools have stopped turning."""
    time.sleep(0.25)
    return server.RUNNER.position()[1:]


def test_jog_keys_turn_one_spool_each(jog):
    # Clockwise winds the left spool in and lets the right one out.
    for keys, expected in (((1, 0), (-6, 0)), ((-1, 0), (0, 0)), ((0, 1), (0, 6)), ((0, -1), (0, 0))):
        assert jog(*keys, press=True).status_code == 200
        jog(0, 0)                                           # a tap: one move of 0.1 s at 10 RPM
        assert _jogged() == pytest.approx(expected)
    s = client.get("/api/run").json()
    assert s["state"] == "running" and s["meta"]["kind"] == "jog" and not s["at_home"]   # connected for the next key
    jog(1, 1, press=True, rpm=1)
    jog(0, 0)
    assert _jogged() == pytest.approx((-0.6, 0.6))
    assert client.post("/api/run/mark-home").json()["at_home"]
    assert client.get("/api/run").json()["state"] == "stopped"
    assert jog(2, 0, press=True).status_code == 422
    assert jog(1, 0, press=True, rpm=0).status_code == 422
    res = jog(1, 0, press=True, rpm=43)
    assert res.status_code == 400 and "42.8 RPM" in res.json()["detail"]


def test_jog_moves_run_at_the_speed_asked():
    bot, keys = Spooler(), server.JogKeys()
    for rpm in (1, 10, 40):                                 # also above the 5 RPM drawing speed
        keys.hold(0, 1, rpm, True)
        (_, steps, ms), _ = keys.next_move(bot, 0.0, 0.0)
        assert abs(steps) / ms * 60000 / bot.STEPS_PER_REV == pytest.approx(rpm, rel=0.02)


def test_jog_stops_when_the_page_goes_quiet(jog):
    jog(0, 1, press=True)
    time.sleep(1.0)
    stopped_at = _jogged()
    assert 24 < stopped_at[1] < 50                          # about 0.6 s at 60 degrees/s
    assert _jogged() == stopped_at


def test_manual_mode_then_home(jog):
    jog(0, -1, press=True, kind="manual")
    jog(0, 0, kind="manual")
    assert _jogged() == pytest.approx((0, -6))
    s = client.get("/api/run").json()
    assert s["meta"]["kind"] == "manual" and not s["at_home"]
    assert client.post("/api/run/home", json={"port": "simulated"}).status_code == 200   # ends the jog first
    assert _wait_run({"done"})["at_home"]


@pytest.mark.parametrize("keys", [(1, 0), (-1, 0), (0, 1), (0, -1), (1, -1), (-1, 1)])
def test_manual_mode_keeps_the_pen_on_the_board(keys):
    bot, held, angles = Spooler(), server.JogKeys(), (0.0, 0.0)
    for _ in range(1500):
        held.hold(*keys, 10, True)
        move = held.next_move(bot, *angles, on_board=True)
        if not move:
            break
        angles = move[1]
        assert bot.off_board(*angles) == 0
    assert move is None and angles != (0.0, 0.0)            # it got to the edge and stopped


def test_manual_mode_can_come_back_onto_the_board():
    bot, held = Spooler(), server.JogKeys()
    angles = bot.ik(-4, 5)                                  # an inch past the left edge
    off = bot.off_board(*angles)
    assert off == pytest.approx(1)
    held.hold(1, 1, 10, True)
    _, angles = held.next_move(bot, *angles, on_board=True) or (None, angles)
    assert bot.off_board(*angles) <= off


def test_home_is_needed_once_after_starting_and_after_the_motors_were_off(monkeypatch):
    runner = server.RobotRunner()
    assert not runner.status()["homed"]                     # only assumed
    runner.mark_home()
    assert runner.status()["homed"]
    server.RUNNER.mark_home()
    monkeypatch.setattr(server.firmware, "build", lambda board: None)
    monkeypatch.setattr(server.firmware, "upload", lambda board, port: None)
    client.post("/api/firmware", json={"port": "simulated"})
    server.RUNNER.wait(5)
    assert client.get("/api/run").json()["homed"]           # nothing was uploaded
    client.post("/api/firmware", json={"port": "/dev/ttyFAKE"})
    server.RUNNER.wait(5)
    assert not client.get("/api/run").json()["homed"]
    assert client.post("/api/run/mark-home").json()["homed"]


def test_a_held_key_never_starts_a_jog_by_itself(jog):
    assert jog(1, 0).json()["state"] not in server.ACTIVE_STATES


def test_jog_leaves_another_robots_position_alone(monkeypatch):
    monkeypatch.setattr(server.RUNNER, "_position", ("TwoLink", 1.0, 2.0))
    assert client.post("/api/run/jog", json={"port": "simulated", "left": 1, "right": 0, "press": True}).status_code == 409


def test_an_app_older_than_its_code_says_so(monkeypatch):
    assert client.get("/api/outdated").json() == {"outdated": False}
    monkeypatch.setattr(server, "STARTED_WITH", [])
    assert client.get("/api/outdated").json() == {"outdated": True}


def test_pause_and_resume_a_run():
    server.RUNNER.mark_home()
    tid = _save(_drawing()["drawing"])["id"]
    try:
        client.post("/api/run", json={"trajectory": tid, "points": 40, "port": "simulated"})
        _wait_run({"running"})
        assert client.post("/api/run/pause").json()["state"] == "paused"
        assert client.post("/api/run/mark-home").status_code == 409     # not while it's running
        assert client.post("/api/run/resume").json()["state"] == "running"
    finally:
        client.post("/api/run/stop")
        server.RUNNER.wait(10)
        server.RUNNER.mark_home()


def test_run_with_points_out_of_reach_is_refused(monkeypatch):
    server.RUNNER.mark_home()
    tid = _save(_drawing()["drawing"])["id"]
    monkeypatch.setattr(server.pipeline, "find_unreachable", lambda robot, path: [0, 1])
    res = client.post("/api/run", json={"trajectory": tid, "points": 10, "port": "simulated"})
    assert res.status_code == 400 and "2 point(s)" in res.json()["detail"]
    assert client.get("/api/run").json()["at_home"]


def test_a_real_port_that_is_missing_fails_the_run():
    server.RUNNER.mark_home()
    client.post("/api/run/jog", json={"port": "/dev/does-not-exist-123", "left": 1, "right": 0, "press": True})
    s = _wait_run({"error"})
    assert "plugged in" in s["error"] and s["at_home"]


def test_ports_hide_entries_without_hardware(monkeypatch):
    port = lambda device, description, hwid: type("P", (), dict(device=device, description=description, hwid=hwid))
    monkeypatch.setattr(server.serial_list_ports, "comports", lambda: [
        port("/dev/ttyUSB1", "n/a", "USB 1"), port("/dev/ttyS0", "n/a", "n/a"), port("/dev/ttyACM0", "Uno", "USB 2")])
    assert [(p["device"], p["description"]) for p in client.get("/api/ports").json()] == [
        ("/dev/ttyACM0", "Uno"), ("/dev/ttyUSB1", "/dev/ttyUSB1"), ("simulated", "Simulated (no robot)")]


def test_huge_uploads_are_refused(monkeypatch):
    monkeypatch.setattr(server, "MAX_UPLOAD_BYTES", 10)
    for url in ("/api/drawings", "/api/trajectories/import"):
        res = client.post(url, files={"file": ("big.dxf", b"x" * 11)})
        assert res.status_code == 400 and "20 MB" in res.json()["detail"]


def test_oldest_drawing_expires(monkeypatch):
    monkeypatch.setattr(server, "MAX_DRAWINGS", 2)
    first, second = _drawing()["drawing"], _drawing()["drawing"]
    client.get(f"/api/drawings/{first}/manual")         # using it makes the other one the oldest
    _drawing()
    assert client.get(f"/api/drawings/{first}/manual").status_code == 200
    assert client.get(f"/api/drawings/{second}/manual").status_code == 404


def test_missing_sample_folder_lists_nothing(monkeypatch):
    monkeypatch.setattr(c, "DXF_FOLDER", "/does/not/exist")
    assert client.get("/api/samples").json() == []


def test_dense_pieces_are_thinned_for_display_only():
    points = [(i, 0) for i in range(11)]
    assert server._display(points, 4) == [[0, 0], [4, 0], [8, 0], [10, 0]]
    assert server._display(points, 5) == [[0, 0], [5, 0], [10, 0]]


def test_long_and_blank_names():
    drawing = _drawing()["drawing"]
    assert _save(drawing, name="x" * 200)["name"] == "x" * 80
    assert _save(drawing, name="   ")["name"] == "box (auto)"
