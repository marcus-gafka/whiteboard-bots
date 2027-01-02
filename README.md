# Whiteboard Bots

Turns DXF drawings into stepper-motor trajectories for the Spooler, and draws them on a
whiteboard. The robot is controlled only through the web app. The Spooler is the "Spool Drawer"
project: a pen hung from two cable spools. Its CAD is in [Onshape](https://cad.onshape.com/documents/a0f8b2d94605e6b5e638534e/w/6cbf2d210ba51717f1379bd4/e/fe78e016740aa415ca81cb47).

## Setup

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

`robots/` also has the kinematics of two other robots, FiveBar and TwoLink. The web app doesn't show them.

## Web app

Click the **Whiteboard Bots** icon in the taskbar. It runs `desktop.py`, which opens the app in its
own Chrome window. Closing the window stops the app, unless the robot is running or the marker isn't
at zero. Then it keeps running in the background, so it doesn't forget where the marker is, and the
icon opens it again.

To run it from a terminal and a browser tab instead (http://127.0.0.1:8000):

```bash
.venv/bin/python app.py
```

The app opens on
**Robot setup**. Its pages are in two groups: **Setup** (Robot setup, Upload firmware, Gearbox test, Set zero) and
**Draw**:

**Trajectory generator** (`/generator`): upload a DXF (or pick a sample from `.DXFS/`) and press
**Load drawing**. Ordering happens in the DXF's own units, with no robot chosen yet, so one
trajectory can later be drawn at any size. The pen starts at the drawing's
bottom-left corner (★), which is where home lands once the drawing is fitted.

Chevrons (›) along each piece show the direction the pen draws it.

- **Auto order**: nearest-neighbour ordering. **Edit this order** copies it into the manual
  editor so you can flip or reorder pieces.
- **Manual order**: build the draw order yourself.
  - **Place** (`P`): click a piece to draw it next. It starts from the end nearest your click.
  - **Cut** (`C`): click a point on a piece to split it in two there.
  - **Flip** (`F`): click a placed piece to reverse the direction it is drawn in.
  - **Undo** (`Ctrl+Z`), **Reset**, and **Auto-finish rest**, which orders whatever is left
    from the current pen position and undoes as one step.
- **Save trajectory** (any time in Auto, once every piece is placed in Manual). Saved
  trajectories are JSON files in `.TRAJECTORIES/` and survive server restarts.

**Robot preview** (`/preview`): pick a saved trajectory, or **Import points…** from a
`.txt` / `.csv` (x, y per line; a blank line starts a new piece; header lines are skipped) or
a trajectory `.json`. Imports are saved as trajectories too. Choose a point
count: the drawing is scaled to fill the drawable area and turned into
`steps1 steps2 interval` commands. Watch it draw at the robot's real timing (the pen and
linkage are interpolated within each move, so playback is smooth at any speed and the
slider scrubs by time) and download the commands as a tab-separated `.txt`. ✕ deletes the
selected saved trajectory. Nothing is sent to a robot from this page.

**Live** (`/live`): where a saved trajectory is sent to the robot (below). The
picture shows the marker where the last move the robot confirmed left it.

**Manual mode** (`/manual`): draw by hand with the same keys as **Set zero** (below). The picture shows the pen
and the line it has drawn since the page opened; **Clear line** clears the picture only. A spool stops turning
if it would take the pen off the whiteboard.

Live and Manual mode show **Requires homing** until zero is set for the first time after the app starts, and
again after a gearbox test or firmware upload. It's a reminder: it doesn't stop you.

### Sending to the robot (USB serial)

On the Live page, pick the trajectory and point count, then the port
(only USB serial devices are listed; ↻ rescans), and press
**Start drawing**. Pause and Stop take effect after the move in progress.

- Each move is one `steps1 steps2 interval` line at 9600 baud, and the firmware
  replies `DONE`. If no `DONE` arrives within the move's duration plus 5 s, the run stops
  with an error.
- Every drawing assumes the pen starts at home (★), or at its first point after **Move to start**. After a run ends or is stopped, the app
  blocks the next one until you **Return pen home** (moves straight back, which draws a line
  because the pen can't lift) or confirm **It's at home**.
- **Move to start** moves the pen from home to the drawing's first point and waits. Keep the cap on for that
  move, then take it off and press **Start drawing**, so there's no line from home to the drawing.
- **Simulated (no robot)** runs the same flow in real time without hardware.
- **Linux:** your user needs serial access:
  `sudo usermod -aG dialout $USER`, then log out and back in.

## Robot setup

The **Robot setup** page (`/setup`) holds the Spooler's geometry, in inches. Its boxes are in
three sections (Geometry, Kinetics and Motor settings), one open at a time: point at a heading to open it. The diagram
redraws as you type; **Save** writes `robot_setup.json`, which the Preview, Live and Gearbox
test pages use.

- There are three workspaces, all x right and y up: **board** (origin at the whiteboard's
  bottom-left corner), **drawing** (the drawable area's bottom-left corner, which is also pen
  home ★) and **robot** (the axis of the left idler). The page shows the pointer in all three.
- **Board → Robot** goes to the centre of the top-left idler and **Board → Drawing** to the
  drawing origin, both from the whiteboard's bottom-left corner. The right side mirrors the left.
- **Full** makes the drawable area the whole whiteboard, with Board → Drawing at (0, 0).
- **Mount** puts the robot where the defaults have it relative to the whiteboard's top-left
  corner: the left idler 1 in left of it and 1 in above. Press it again if you change the height.
- In the picture, the marker and its strings follow the mouse over the board (the robot doesn't
  move). Drag a rectangle to make it the drawable area; hold **Shift** to keep it symmetric
  about the middle of the board. Press **Save** to keep it.
- On every picture of the robot, the spokes turn with the spools and the dots move with the strings.
- Idler distance (whiteboard width − 2 × Board → Robot x) and mount distance (idler distance −
  2 × 5.965483) are worked out for you.
- Each spool sits at a fixed spot relative to its idler (`SPOOL_FROM_IDLER` in
  `robots/Spooler.py`), so it moves with Board → Robot.
- Spool pitch is the spacing of the spool's grooves (travel along its axis per turn). One spool
  turn lets out √((π × spool diameter)² + spool pitch²) of string. Full ratio is that divided by
  the spool ratio: the string let out per motor turn, which is what the motion uses. Tick ratio is the string let out
  per motor microstep.
- Each cable leaves the outer side of its spool, goes over the top of its idler and around the
  outer side, and runs down to the pen. The wrap around the idler counts towards the cable length.
- **Drawing speed** is the RPM of the faster spool, for drawings, jogs and returning home. Moves start
  at full speed without a ramp, so raise it a little at a time. The Uno's limit is 8000 steps/s.
- Saving is refused while the robot is running or the pen isn't at home.

The drawable area starts as 30 × 18 in, with Board → Drawing at (3, 3).

## Set zero

The **Set zero** page (`/zero`) shows where zero is: the drawing origin, which is pen home (★).
Turn the spools to bring the marker there, like an Etch A Sketch: hold **A** / **D** for the left spool and
**←** / **→** for the right one (or hold the buttons), then press **Set zero here**, which does the same as
**It's at home** on the Live page. A and ← turn counterclockwise, D and → clockwise, seen from the front, so
D and ← wind string in. **Jog speed** is the spool's RPM: 10 to start with, and lower is better for small moves. The spools stop when you let go, or
within a second if the page stops responding. The app stays connected for 10 s after the last key.
After a jog, drawing is blocked until zero is set.
On Linux and macOS the port is set so that reconnecting doesn't reset the board, because a reset
switches the motors off. The first connection after plugging in the USB cable still resets it. The app assumes the marker is at zero when it starts.

## Upload firmware

The **Upload firmware** page (`/firmware`) builds `firmware/plotter/plotter.ino` and puts it on an Uno or
Mega 2560. Do this once for a new board, and again when the sketch changes. Uploading switches the motors
off, so the marker can move: set zero again afterwards. With the simulated port it only builds.

It uses [arduino-cli](https://github.com/arduino/arduino-cli/releases) in `~/.local/bin` (or anywhere on the
`PATH`), with Uno and Mega support installed once:

```bash
arduino-cli core update-index && arduino-cli core install arduino:avr
```

## Gearbox test

The **Gearbox test** page (`/gearbox`) turns either spool, or both at once, forward and back
to check a new gearbox. The defaults are 20 spool turns each way at 20 RPM. The gears are 12T on the motor
and 42T on the spool (3.5:1), so that is 70 motor turns.

You need an Uno R3 (or Mega 2560), a STEP/DIR stepper driver (A4988, DRV8825, TMC2208...) per motor
and a separate motor supply, usually 12 V. The board can't power the motor itself.

| Driver | Motor 1 (left) | Motor 2 (right) |
|---|---|---|
| STEP | D2 | D3 |
| DIR | D5 | D6 |
| EN | D8 | D8 |
| VDD, GND (logic) | 5V, GND | 5V, GND |

- On a bare A4988 or DRV8825, join RESET and SLEEP. On an A4988, tie MS1, MS2 and MS3 to 5V
  for 1/16 steps. The DRV8825's equivalent (M2 to 5V only) is also 1/16.
- Motor supply goes to VMOT and GND, with a 100 µF capacitor across them at the driver. Join
  the supply ground to the Uno ground.
- Find the motor's two coils with a multimeter: two wires with a few ohms between them are
  one coil. Put one coil on 1A/1B and the other on 2A/2B.
- Set the driver's current limit before the first run.
- **Never connect or disconnect the motor while the driver is powered.** It kills the driver.

A CNC Shield uses the same pins: motor 1's driver goes in the X socket and motor 2's in Y.

Put the firmware on the board with the **Upload firmware** page.

The test uses the spool ratio and microstepping from the **Robot setup** page.

## Layout

| Path | Purpose |
|---|---|
| `app.py`, `desktop.py` | Start the web app in a browser tab, or in its own window |
| `core/pipeline.py` | Processing pipeline (DXF → fitted, ordered points → trajectory, linkage poses) |
| `core/trajectory_store.py` | Saved trajectories (`.TRAJECTORIES/*.json`) |
| `core/runner.py` | Background sender that streams moves to the robot |
| `core/robot_setup.py` | Saved Spooler geometry (`robot_setup.json`) |
| `core/firmware.py` | Builds and uploads the Arduino firmware |
| `core/gearbox.py` | Gear ratio and gearbox test move |
| `paths/` | DXF sampling, board fitting, automatic and manual ordering |
| `robots/` | Kinematics for each robot |
| `comms/` | Wire protocol, USB serial transport, simulated robot |
| `webapp/` | FastAPI server and static frontend |
| `firmware/plotter/` | Arduino firmware for the Uno R3 / Mega 2560 |

## Tests

```bash
.venv/bin/python -m pytest -q
```

This takes about a minute and never touches the robot, the running app or your saved files. The web pages
(`tests/pages.mjs`) are checked in headless Chrome, which needs Google Chrome and Node 22. The firmware is
compiled for this computer and run with a pretend clock (`tests/firmware_sim.cpp`), which needs `g++`. Those
tests are skipped when the tools are missing. They don't replace a real build on the Upload firmware page.
