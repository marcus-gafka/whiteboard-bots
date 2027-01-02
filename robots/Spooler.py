import math
from dataclasses import dataclass, fields

import numpy as np

from core.gearbox import GEAR_RATIO, MAX_STEPS_PER_SEC, MOTOR_STEPS_PER_REV
from robots.Robot import Robot

# How far each mount sits in from its idler, from the CAD (inches).
MOUNT_INSET = 5.965483

# Left spool's axis relative to the left idler's. Both sit on the same mount, so
# this moves with the idler: (1.653, 27.046) on the board with the idler at (-1, 25).
SPOOL_FROM_IDLER = (2.653, 2.046)


class SetupError(ValueError):
    """A geometry that can't work (message is user-facing)."""


@dataclass
class SpoolerSetup:
    """Everything the Robot setup page edits. Lengths are in inches, and all
    offsets are in the board workspace (from the whiteboard's bottom-left corner)."""

    board_width: float = 36.0
    board_height: float = 24.0
    # Centre of the top-left idler. The right idler mirrors it.
    idler_offset_x: float = -1.0
    idler_offset_y: float = 25.0
    idler_diameter: float = 1.0
    # Drawable area; the offset is its bottom-left corner.
    draw_width: float = 30.0
    draw_height: float = 18.0
    draw_offset_x: float = 3.0
    draw_offset_y: float = 3.0
    spool_diameter: float = 3.5
    spool_ratio: float = GEAR_RATIO  # motor turns per spool turn
    spool_pitch: float = 0.135  # groove spacing: travel along the spool's axis per turn
    microsteps: int = 16
    drawing_speed: float = 5.0  # RPM of the faster spool

    @property
    def idler_distance(self):
        return self.board_width - 2 * self.idler_offset_x

    @property
    def string_per_turn(self):
        """String let out per spool turn: one loop of the groove's helix."""
        return math.hypot(math.pi * self.spool_diameter, self.spool_pitch)

    @property
    def full_ratio(self):
        """String let out per motor turn."""
        return self.string_per_turn / self.spool_ratio

    @property
    def tick_ratio(self):
        """String let out per tick (one motor microstep)."""
        return self.full_ratio / (MOTOR_STEPS_PER_REV * self.microsteps)

    @property
    def mount_distance(self):
        return self.idler_distance - 2 * MOUNT_INSET

    @property
    def max_speed(self):
        """The fastest the Uno can turn a spool, in RPM."""
        return MAX_STEPS_PER_SEC * 60 / (MOTOR_STEPS_PER_REV * self.microsteps * self.spool_ratio)

    def check(self):
        """Raises SetupError for sizes no robot could be built from."""
        for f in fields(self):
            value = getattr(self, f.name)
            if not math.isfinite(value) or ("offset" not in f.name and value <= 0):
                raise SetupError(f"{f.name.replace('_', ' ').capitalize()} must be more than 0.")
        if self.drawing_speed > self.max_speed:
            raise SetupError(f"Drawing speed is too fast for the Uno: with this spool ratio and microstepping "
                             f"the limit is {math.floor(self.max_speed * 10) / 10} RPM.")
        if self.spool_pitch >= self.spool_diameter:
            raise SetupError("Spool pitch is the spacing between grooves, so it must be less than the spool diameter.")
        if self.mount_distance <= 0:
            raise SetupError("The idlers are too close together to fit the mounts between them.")
        if math.hypot(*SPOOL_FROM_IDLER) < (self.spool_diameter + self.idler_diameter) / 2:
            raise SetupError("The spool and idler overlap.")


class Spooler(Robot):
    """A pen hung from two cables. Each cable runs from the outer side of its
    spool, around the outer side of an idler near a top corner of the
    whiteboard, and down to the pen. The right side mirrors the left about the
    whiteboard's vertical centre line.

    Three workspaces, all x right and y up, differing only in their origin:
      board    the whiteboard's bottom-left corner
      drawing  the drawable area's bottom-left corner (what ik() takes; the
               shared Robot code calls this one "board")
      robot    the axis of the left idler
    """

    name = "Spooler"
    LINK_KIND = "cable"

    def __init__(self, setup=None):
        self.setup = s = setup or SpoolerSetup()
        s.check()
        self.DRAWABLE_WIDTH, self.DRAWABLE_HEIGHT = s.draw_width, s.draw_height
        # Drawing -> robot
        self.OFFSET_X, self.OFFSET_Y = s.draw_offset_x - s.idler_offset_x, s.draw_offset_y - s.idler_offset_y
        self.STEPS_PER_REV = MOTOR_STEPS_PER_REV * s.microsteps * s.spool_ratio
        self.MAX_RPM = s.drawing_speed
        super().__init__()

        self.spool_r, self.idler_r = s.spool_diameter / 2, s.idler_diameter / 2
        self.idler_x = (0.0, s.idler_distance)
        spool_x, self.spool_y = SPOOL_FROM_IDLER
        self.spool_x = (spool_x, s.idler_distance - spool_x)

        # Where the cable touches both the left spool and idler on their outer
        # sides, as an angle around either one (the right side is mirrored).
        # This straight stretch never changes, so it doesn't affect the motion.
        gap = math.hypot(spool_x, self.spool_y)
        self.arrive = (math.atan2(-self.spool_y, -spool_x)
                       - math.acos((self.spool_r - self.idler_r) / gap)) % (2 * math.pi)

        # The whiteboard in the robot workspace, and a view that fits it and every circle.
        x0, y0 = -s.idler_offset_x, -s.idler_offset_y
        self.whiteboard = (x0, y0, x0 + s.board_width, y0 + s.board_height)
        circles = self.get_spools() + self.get_idlers()
        self.MIN_PLOT_X = min([x0] + [x - r for x, _, r in circles])
        self.MAX_PLOT_X = max([x0 + s.board_width] + [x + r for x, _, r in circles])
        self.MIN_PLOT_Y = min([y0] + [y - r for _, y, r in circles])
        self.MAX_PLOT_Y = max([y0 + s.board_height] + [y + r for _, y, r in circles])

        # Cable lengths with the pen at home (motor angle 0).
        self.home_lengths = [cable[0] for cable in self._cables(*self.apply_board_offset(*self.START_XY))]

    def _cable(self, side, x, y):
        """(length, leave_point, wrap) of one cable with the pen at robot-frame
        (x, y); side 0 is left. Length runs from where the cable meets the
        idler; wrap is how far it bends around the idler, in radians."""
        r, cx = self.idler_r, self.idler_x[side]
        mirror = -1 if side else 1  # the right side is the left one mirrored
        dx, dy = mirror * (x - cx), y
        d = math.hypot(dx, dy)
        if dy >= -r:
            raise ValueError("The pen must hang below the idlers.")
        # Where the cable leaves the idler, as an angle past straight up.
        leave = math.atan2(dy, dx) - math.acos(r / d) + 2 * math.pi
        point = np.array([cx + mirror * r * math.cos(leave), r * math.sin(leave)])
        wrap = leave - self.arrive
        return math.sqrt(d * d - r * r) + r * wrap, point, wrap

    def _cables(self, x, y):
        return self._cable(0, x, y), self._cable(1, x, y)

    def ik(self, x, y):
        x, y = self.apply_board_offset(x, y)
        cables = self._cables(x, y)
        # Cables only pull, so the pen has to hang between them.
        if not cables[0][1][0] < x < cables[1][1][0]:
            raise ValueError("The pen must hang between the idlers.")
        if min(cables[0][2], cables[1][2]) < 0:
            raise ValueError("The cable must bend around the idler.")
        return tuple((length - home) / self.setup.string_per_turn * 360
                     for (length, _, _), home in zip(cables, self.home_lengths))

    def fk(self, theta1_deg, theta2_deg):
        target = np.array([home + t / 360 * self.setup.string_per_turn
                           for home, t in zip(self.home_lengths, (theta1_deg, theta2_deg))])
        # Newton's method. Moving the pen along a cable changes that cable's
        # length one for one, so the Jacobian rows are the cable directions.
        tip = np.array([self.setup.idler_distance / 2, -self.setup.idler_distance / 2 - self.idler_r])
        for _ in range(50):
            lengths, leaves, _ = zip(*self._cables(*tip))
            error = target - lengths
            if max(abs(error)) < 1e-9:
                return {"tip": tip, "leave1": leaves[0], "leave2": leaves[1]}
            rows = np.array([(tip - q) / np.linalg.norm(tip - q) for q in leaves])
            step = np.linalg.solve(rows, error)
            # Stay below the idlers, where the lengths are defined.
            room = -self.idler_r - tip[1]
            if step[1] > 0.9 * room:
                step *= 0.9 * room / step[1]
            tip = tip + step
        raise ValueError("FK impossible: no pen position matches these cable lengths")

    def off_board(self, theta1_deg, theta2_deg):
        """How far the pen is past the whiteboard's edge at these motor angles
        (0 on the board), or infinity where it can't hang."""
        try:
            x, y = self.fk(theta1_deg, theta2_deg)["tip"]
            self.ik(*self.apply_inverse_board_offset(x, y))
        except ValueError:
            return math.inf
        x0, y0, x1, y1 = self.whiteboard
        return math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))

    def get_links(self, theta1_deg, theta2_deg):
        pts = self.fk(theta1_deg, theta2_deg)
        (left, right), nx, ny = self.get_bases(), math.cos(self.arrive), math.sin(self.arrive)
        spool, idler = self.spool_r, self.idler_r
        return [
            (pts["tip"], pts["leave1"]),
            (pts["tip"], pts["leave2"]),
            ((self.idler_x[0] + idler * nx, idler * ny), (left[0] + spool * nx, left[1] + spool * ny)),
            ((self.idler_x[1] - idler * nx, idler * ny), (right[0] - spool * nx, right[1] + spool * ny)),
        ]

    def get_bases(self):
        return [(x, self.spool_y) for x in self.spool_x]

    def get_spools(self):
        """[(x, y, radius)], left then right; same for get_idlers()."""
        return [(x, y, self.spool_r) for x, y in self.get_bases()]

    def get_idlers(self):
        return [(x, 0.0, self.idler_r) for x in self.idler_x]

    def problems(self):
        """User-facing reasons this setup can't be saved, and the drawable
        area's unreachable corners (drawing coordinates)."""
        s, w, h = self.setup, self.DRAWABLE_WIDTH, self.DRAWABLE_HEIGHT
        messages, bad = [], []
        eps = 1e-9
        if (s.draw_offset_x < -eps or s.draw_offset_y < -eps or s.draw_offset_x + w > s.board_width + eps
                or s.draw_offset_y + h > s.board_height + eps):
            messages.append("The drawable area goes past the edge of the whiteboard.")
        for corner in ((0.0, 0.0), (w, 0.0), (0.0, h), (w, h)):
            try:
                self.ik(*corner)
            except ValueError:
                bad.append(list(corner))
        if bad:
            messages.append("The pen can't reach the drawable area's red corners: "
                            "it has to hang below and between the idlers, "
                            "with each cable bent around its idler.")
        return messages, bad
