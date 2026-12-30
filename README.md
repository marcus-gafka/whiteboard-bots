# Whiteboard Bots

Turns DXF drawings into stepper-motor trajectories for three drawing robots
(FiveBar, Spooler, TwoLink). The robots are controlled only through the web app.
The Spooler is the "Spool Drawer" project: a pen hung from two cable spools. Its
CAD is in [Onshape](https://cad.onshape.com/documents/a0f8b2d94605e6b5e638534e/w/6cbf2d210ba51717f1379bd4/e/fe78e016740aa415ca81cb47).

## Setup

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

## Web app

```bash
.venv/bin/python app.py
```

This opens http://127.0.0.1:8000 in the browser. The app has one page per step:

**1 · Trajectory generator** (`/`): upload a DXF (or pick a sample from `.DXFS/`) and press
**Load drawing**. Ordering happens in the DXF's own units, with no robot chosen yet, so one
trajectory can later be drawn by any robot at any size. The pen starts at the drawing's
bottom-left corner (★), which is where every robot's home lands once the drawing is fitted.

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

**2 · Robot preview** (`/preview`): pick a saved trajectory, or **Import points…** from a
`.txt` / `.csv` (x, y per line; a blank line starts a new piece; header lines are skipped) or
a trajectory `.json`. Imports are saved as trajectories too. Choose a robot and a point
count: the drawing is scaled to fill that robot's board and turned into
`steps1 steps2 interval` commands. Watch it draw at the robot's real timing (the pen and
linkage are interpolated within each move, so playback is smooth at any speed and the
slider scrubs by time) and download the commands as a tab-separated `.txt`. ✕ deletes the
selected saved trajectory. Nothing is sent to a robot from this page.

**3 · Live** (`/live`): the only place a trajectory is sent to the robot (below). The live
view of the robot's state isn't built yet; it shows "No robot connected".

### Sending to the robot (USB serial)

On the Live page, pick the trajectory, robot and point count, then use **Send to robot**. Pick the port
(only USB serial devices are listed; ↻ rescans) and baud rate (default 9600), then
**Start drawing**. Pause and Stop take effect after the move in progress.

- The protocol is unchanged: one `steps1 steps2 interval` line per move, and the firmware
  replies `DONE`. If no `DONE` arrives within the move's duration plus 5 s, the run stops
  with an error.
- Every drawing assumes the pen starts at home (★). After a run ends or is stopped, the app
  blocks the next one until you **Return pen home** (moves straight back, which draws a line
  because the pen can't lift) or confirm **It's at home**.
- **Simulated (no robot)** runs the same flow in real time without hardware.
- **Linux:** your user needs serial access:
  `sudo usermod -aG dialout $USER`, then log out and back in.

## Gearbox test

The **Gearbox test** page (`/gearbox`) turns one spool forward and back to check a new
gearbox. The defaults are 20 spool turns each way at 20 RPM. The gears are 12T on the motor
and 42T on the spool (3.5:1), so that is 70 motor turns.

You need an Uno R3 (or Mega 2560), a STEP/DIR stepper driver (A4988, DRV8825, TMC2208...)
and a separate motor supply, usually 12 V. The board can't power the motor itself.

| Uno / Mega | Driver |
|---|---|
| D2 | STEP |
| D5 | DIR |
| D8 | EN |
| 5V, GND | VDD, GND (logic) |

- On a bare A4988 or DRV8825, join RESET and SLEEP. On an A4988, tie MS1, MS2 and MS3 to 5V
  for 1/16 steps. The DRV8825's equivalent (M2 to 5V only) is also 1/16.
- Motor supply goes to VMOT and GND, with a 100 µF capacitor across them at the driver. Join
  the supply ground to the Uno ground.
- Find the motor's two coils with a multimeter: two wires with a few ohms between them are
  one coil. Put one coil on 1A/1B and the other on 2A/2B.
- Set the driver's current limit before the first run.
- **Never connect or disconnect the motor while the driver is powered.** It kills the driver.

A CNC Shield uses the same pins: put the driver in the X socket.

Load `firmware/plotter/plotter.ino` with the Arduino IDE (board: Arduino Uno). Close its
Serial Monitor before starting a test, because only one program can use the port.

The drawing pages don't match this hardware yet: `robots/Robot.py` still has the old motor's
speed and steps per turn, and `robots/Spooler.py` has placeholder board and spool sizes.

## Layout

| Path | Purpose |
|---|---|
| `core/pipeline.py` | Processing pipeline (DXF → fitted, ordered points → trajectory, linkage poses) |
| `core/trajectory_store.py` | Saved trajectories (`.TRAJECTORIES/*.json`) |
| `core/runner.py` | Background sender that streams moves to the robot |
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
