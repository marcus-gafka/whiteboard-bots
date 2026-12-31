"""Spool gearbox numbers and the back-and-forth test move built from them."""

# From the Spool Drawer CAD (link in README): 10 DP gears, pinion on the motor shaft.
PINION_TEETH = 12
SPOOL_TEETH = 42
GEAR_RATIO = SPOOL_TEETH / PINION_TEETH  # motor revs per spool rev

MOTOR_STEPS_PER_REV = 200  # 1.8 degree NEMA17

# The Uno's step loop gets uneven above this.
MAX_STEPS_PER_SEC = 8000

RAMP_SECONDS = 1.0


class GearboxError(ValueError):
    """A test that can't be run as asked (message is user-facing)."""


def oscillation(spool_revs, spool_rpm, microsteps, ratio=GEAR_RATIO):
    """(steps, steps_per_sec, accel) for one stroke of `spool_revs`."""
    steps_per_spool_rev = MOTOR_STEPS_PER_REV * microsteps * ratio
    speed = round(steps_per_spool_rev * spool_rpm / 60)
    if speed > MAX_STEPS_PER_SEC:
        limit = MAX_STEPS_PER_SEC * 60 / steps_per_spool_rev
        raise GearboxError(f"Too fast for the Uno at 1/{microsteps} microstepping: "
                           f"the limit is {limit:.0f} spool RPM.")
    speed = max(speed, 1)
    return round(steps_per_spool_rev * spool_revs), speed, max(1, round(speed / RAMP_SECONDS))
