import math

import pytest
from fastapi.testclient import TestClient

from core import pipeline, robot_setup
from robots.Spooler import SetupError, Spooler, SpoolerSetup
from webapp import server

client = TestClient(server.app)


def test_default_drawable_area():
    s = SpoolerSetup()
    assert (s.draw_width, s.draw_height, s.draw_offset_x, s.draw_offset_y) == (30, 18, 3, 3)
    assert Spooler(s).problems() == ([], [])


def test_idler_and_mount_distances_follow_the_idler_offset():
    s = SpoolerSetup(board_width=36, idler_offset_x=-1)
    assert s.idler_distance == 38
    assert s.mount_distance == pytest.approx(38 - 2 * 5.965483)
    assert SpoolerSetup(board_width=36, idler_offset_x=2).idler_distance == 32


def test_board_drawing_and_robot_workspaces():
    bot = Spooler(SpoolerSetup(idler_offset_x=-1, idler_offset_y=25, draw_offset_x=5, draw_offset_y=3))
    assert bot.apply_board_offset(0, 0) == (6, -22)          # drawing origin, from the left idler
    assert bot.whiteboard == (1, -25, 37, -1)
    assert bot.get_spools() == [(2.653, 2.046, 1.75), (38 - 2.653, 2.046, 1.75)]
    assert bot.get_idlers() == [(0, 0, 0.5), (38, 0, 0.5)]
    geo = pipeline.robot_geometry(bot)                       # drawing workspace
    assert geo["whiteboard"] == [-5, -3, 31, 21]
    assert geo["spools"] == [pytest.approx(c) for c in ([-3.347, 24.046, 1.75], [29.347, 24.046, 1.75])]
    assert geo["idlers"] == [[-6, 22, 0.5], [32, 22, 0.5]]


def test_cable_is_tangent_to_spool_and_idler_and_mirrored():
    bot = Spooler()
    links = bot.get_links(*bot.ik(15, 9))                    # middle of the board
    (sx, sy, sr), (ix, iy, ir) = bot.get_spools()[0], bot.get_idlers()[0]
    (qx, qy), (px, py) = links[2]
    assert math.hypot(px - sx, py - sy) == pytest.approx(sr)
    assert math.hypot(qx - ix, qy - iy) == pytest.approx(ir)
    ux, uy = qx - px, qy - py
    assert ux * (px - sx) + uy * (py - sy) == pytest.approx(0, abs=1e-9)
    assert ux * (qx - ix) + uy * (qy - iy) == pytest.approx(0, abs=1e-9)
    for left, right in ((links[0], links[1]), (links[2], links[3])):
        for (lx, ly), (rx, ry) in zip(left, right):
            assert (rx, ry) == pytest.approx((38 - lx, ly))


def test_cable_length_includes_the_wrap_around_the_idler():
    # Below the idler's outer edge: bent from where it meets the idler to
    # pointing straight down, then 10 straight.
    bot = Spooler()
    x, y, r = bot.get_idlers()[0]
    length, leave, wrap = bot._cable(0, x - r, y - 10)
    assert length == pytest.approx(10 + r * wrap)
    assert bot.arrive + wrap == pytest.approx(math.pi)
    assert tuple(leave) == pytest.approx((x - r, y))
    x, y, r = bot.get_idlers()[1]
    assert bot._cable(1, x + r, y - 10)[0] == pytest.approx(length)


@pytest.mark.parametrize("diameter", [0.01, 1, 3])
def test_ik_fk_round_trip_over_nearly_the_whole_board(diameter):
    bot = Spooler(SpoolerSetup(idler_diameter=diameter, draw_width=32, draw_height=20,
                               draw_offset_x=2, draw_offset_y=2))
    for i in range(17):
        for j in range(11):
            x, y = 2.0 * i, 2.0 * j
            tip = bot.fk(*bot.ik(x, y))["tip"]
            assert bot.apply_inverse_board_offset(*tip) == pytest.approx((x, y), abs=1e-6)


def test_steps_use_the_spool_ratio():
    assert Spooler().STEPS_PER_REV == 200 * 16 * 3.5
    assert Spooler(SpoolerSetup(spool_ratio=1)).calc_steps(0, 0, 360, 0)[0] == -3200


def test_full_ratio_is_string_per_motor_turn_and_drives_the_steps():
    assert SpoolerSetup().full_ratio == pytest.approx(math.sqrt((3.5 * math.pi) ** 2 + 0.135 ** 2) / 3.5)
    s = SpoolerSetup(spool_diameter=4 / math.pi, spool_pitch=1, spool_ratio=4, microsteps=8)
    ratio = math.sqrt(17) / 4
    assert s.full_ratio == pytest.approx(ratio)
    assert s.tick_ratio == pytest.approx(ratio / (200 * 8))
    bot = Spooler(s)
    (home, *_), (there, *_) = bot._cable(0, *bot.apply_board_offset(0, 0)), bot._cable(0, *bot.apply_board_offset(6, 4))
    steps = bot.calc_steps(*bot.ik(0, 0), *bot.ik(6, 4))[0]
    assert -steps == pytest.approx((there - home) / ratio * 200 * 8, abs=0.51)


def test_setup_file_with_missing_or_unknown_values_still_loads(setup_file):
    setup_file.write_text('{"spool_offset_x": 1.653, "draw_width": 20}')
    assert robot_setup.load(str(setup_file)) == SpoolerSetup(draw_width=20)


def test_points_above_or_outside_the_idlers_are_unreachable():
    points = [(6, 4), (6, 23), (-5, 4), (35, 4)]
    assert pipeline.find_unreachable(Spooler(), points) == [1, 2, 3]


def test_api_saves_and_everything_uses_it(setup_file):
    view = client.get("/api/setup").json()
    assert view["problems"] == [] and not setup_file.exists()
    new = {**view["setup"], "draw_width": 20, "draw_offset_x": 8}
    assert client.post("/api/setup/check", json=new).json()["board"]["width"] == 20
    assert client.get("/api/setup").json()["setup"]["draw_width"] == 30   # checking doesn't save
    assert client.put("/api/setup", json=new).status_code == 200
    assert robot_setup.load(str(setup_file)).draw_width == 20
    assert client.get("/api/run/position").json()["board"]["width"] == 20


def test_unusable_setups_are_not_saved(setup_file):
    base = client.get("/api/setup").json()["setup"]
    for bad in ({"spool_diameter": 0}, {"board_width": 10}, {"draw_width": 34}, {"idler_offset_y": 20.8}, {"spool_diameter": 6}, {"spool_pitch": 0}, {"spool_pitch": 11}, {"drawing_speed": 0}, {"drawing_speed": 43}):
        assert client.put("/api/setup", json={**base, **bad}).status_code == 400, bad
    assert not setup_file.exists()
    view = client.post("/api/setup/check", json={**base, "idler_offset_y": 20.8}).json()
    assert view["bad_corners"] == [[0, 18], [30, 18]] and view["problems"]


def test_setup_is_locked_unless_the_pen_is_home(setup_file, monkeypatch):
    base = client.get("/api/setup").json()["setup"]
    idle = server.RUNNER.status()
    for change in ({"state": "running"}, {"at_home": False}):
        monkeypatch.setattr(server.RUNNER, "status", lambda: {**idle, **change})
        assert client.put("/api/setup", json=base).status_code == 409
    assert not setup_file.exists()


def test_broken_setup_file_is_reported(setup_file):
    setup_file.write_text("{oops")
    with pytest.raises(SetupError, match="robot_setup.json"):
        robot_setup.load(str(setup_file))
    assert client.get("/api/run/position").status_code == 400


def _taut_string(bot, side, x, y, n=20000):
    """Length of a string pulled tight from its spool, over the idler's outer
    side, to the pen: measured around a many-sided polygon, with none of the
    tangent formulas the robot uses."""
    (sx, sy), rim = bot.get_links(0, 0)[2 + side][1], bot.get_idlers()[side]
    if side:   # mirror the right side onto the left
        width = bot.setup.idler_distance
        sx, x = width - sx, width - x
    angles = [math.pi / 2 + math.pi * i / n for i in range(n + 1)]        # top, outer side, bottom
    pts = [(rim[2] * math.cos(a), rim[2] * math.sin(a)) for a in angles]
    # A tight string touches the polygon at the corners that stick out furthest as seen from each end.
    first = max(range(n + 1), key=lambda i: math.atan2((pts[i][1] - sy), (sx - pts[i][0])))
    last = max(range(n + 1), key=lambda i: math.atan2(-(pts[i][0] - x), pts[i][1] - y))
    return (math.dist((sx, sy), pts[first]) + sum(math.dist(pts[i], pts[i + 1]) for i in range(first, last))
            + math.dist(pts[last], (x, y))), last


@pytest.mark.parametrize("side", [0, 1])
def test_string_length_follows_the_moving_contact_point(side):
    bot = Spooler(SpoolerSetup(idler_diameter=1))
    points = [(0, 0), (12, 0), (0, 8), (12, 8), (6, 4)]
    home, _ = _taut_string(bot, side, *bot.apply_board_offset(0, 0))
    contacts = set()
    for p in points:
        length, contact = _taut_string(bot, side, *bot.apply_board_offset(*p))
        contacts.add(contact)
        let_out = bot.ik(*p)[side] / 360 * bot.setup.string_per_turn
        assert let_out == pytest.approx(length - home, abs=1e-5)
    assert len(contacts) == len(points)      # the string leaves the idler somewhere new each time


def test_the_whole_whiteboard_can_be_drawable(setup_file):
    base = client.get("/api/setup").json()["setup"]
    full = {**base, "draw_width": base["board_width"], "draw_height": base["board_height"],
            "draw_offset_x": 0, "draw_offset_y": 0}
    assert client.put("/api/setup", json=full).status_code == 200
    bot = Spooler(robot_setup.load(str(setup_file)))
    grid = [(x, y) for x in range(37) for y in range(25)]
    assert pipeline.find_unreachable(bot, grid) == []
    for p in grid:
        assert bot.apply_inverse_board_offset(*bot.fk(*bot.ik(*p))["tip"]) == pytest.approx(p, abs=1e-6)


@pytest.mark.parametrize("step", [(0.01, 0), (-0.01, 0), (0, 0.01), (0, -0.01)])
def test_jog_moves_the_pen_the_way_it_says(step):
    bot = Spooler()
    tip = bot.apply_inverse_board_offset(*bot.fk(*bot.jog_angles(*step))["tip"])
    assert tip == pytest.approx(step, abs=1e-4)


def test_drawing_speed_sets_the_pace():
    slow, fast = Spooler(SpoolerSetup(drawing_speed=5)), Spooler(SpoolerSetup(drawing_speed=20))
    assert slow.calc_steps(0, 0, 360, 90)[2] == pytest.approx(12000, abs=1)    # one spool turn at 5 RPM
    assert fast.calc_steps(0, 0, 360, 90)[2] == pytest.approx(3000, abs=1)
    with pytest.raises(SetupError, match="42.8 RPM"):
        SpoolerSetup(drawing_speed=43).check()


def test_short_moves_never_go_faster_than_the_drawing_speed():
    bot = Spooler(SpoolerSetup(drawing_speed=40))
    for steps in range(1, 30):
        _, _, ms = bot.calc_steps(0, 0, steps * 360 / bot.STEPS_PER_REV, 0)
        assert steps / ms * 1000 <= 40 * bot.STEPS_PER_REV / 60 + 1e-6


def test_idlers_too_close_for_the_mounts_are_refused():
    with pytest.raises(SetupError, match="too close together"):
        SpoolerSetup(board_width=9).check()


def test_cable_lengths_no_position_matches_are_refused():
    with pytest.raises(ValueError):
        Spooler().fk(-2000, -2000)


def test_failed_save_leaves_the_old_setup_alone(tmp_path):
    path = str(tmp_path / "setup.json")
    robot_setup.save(path, SpoolerSetup(draw_width=20))
    with pytest.raises(SetupError, match="edge of the whiteboard"):
        robot_setup.save(path, SpoolerSetup(draw_width=35))
    assert robot_setup.load(path).draw_width == 20 and not (tmp_path / "setup.json.tmp").exists()


def test_api_defaults_ignore_the_saved_setup(setup_file):
    robot_setup.save(str(setup_file), SpoolerSetup(draw_width=20))
    assert client.get("/api/setup/defaults").json()["setup"]["draw_width"] == 30
