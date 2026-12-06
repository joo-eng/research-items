# LEGO XY Plotter

A pen plotter built from LEGO SPIKE Prime that draws pictures made by kids. A kid draws on a web page, the drawing is saved as a CSV, and a Python program on the laptop sends it to three SPIKE hubs over Bluetooth.

*README written with help from Claude.*

## How it works

```
drawing-pad.html  ──CSV──►  plotter.py (laptop)  ──Bluetooth──►  3 SPIKE hubs
```

- **`drawing-pad.html`**: a simple drawing page. **Save my picture** downloads the drawing as a CSV.
- **`plotter.py`**: runs on the laptop. It reads the CSV, converts each point to motor angles, and sends move commands to the hubs one point at a time.
- **`plotbot.py`**: runs on each hub. It moves its motor when told to and reports back when it gets there.

## Hardware

| Hub | Moves | Motor | Sensors |
|---|---|---|---|
| X1 | X cart 1 | port A | none |
| X2 | X cart 2 | port A | force sensors on D and F (ends of the X track) |
| Y | Y cart and pen | port A (cart), port B (pen) | force sensors on C and E (ends of the Y track) |

When an X sensor is pressed, the laptop stops both X carts at the same moment so the beam stays straight. When a Y sensor is pressed, the Y hub stops on its own.

## Setup

**Requirements:** Python 3, plus:

```
python3 -m pip install mpremote bleak
```

**1. Load the hubs (once).** Close the SPIKE App, plug in each hub by USB, and run:

```
mpremote cp spikecomm.py :spikecomm.py
mpremote cp plotbot.py :plotbot.py
```

**2. Start the hubs (every session).** Plug in each hub and run its file, then unplug it once it prints `ready`:

```
mpremote run hub_x1.py
mpremote run hub_x2.py
mpremote run hub_y.py
```

**3. Connect.**

```
cd ~/Desktop/final_project/plotter-py
python3 plotter.py
```

The first time, allow Terminal to use Bluetooth when macOS asks.

## Calibration (once)

1. `autohome`: drives each axis to its home sensor and sets 0.
2. Drive the pen to the paper's top-left corner with `x` and `y`, then `set left` and `set top`.
3. Drive to the bottom-right corner, then `set right` and `set bottom`.
4. Lower the pen with `pen 10` until it touches the paper, then `set pendown`. Raise it, then `set penup`.
5. `corners` to check.

Keep the paper edges slightly inside the sensors. Calibration is saved in `calibration.json`, and every plot auto-homes first.

## Drawing

Open `drawing-pad.html`, draw, and click **Save my picture**. Then:

```
plot robot-drawing-2026-12-05.csv
```

Press **Ctrl+C** at any time to stop all motors and lift the pen.

## Commands

| Command | What it does |
|---|---|
| `x 100`, `y -50` | move the pen by motor degrees |
| `x1 20`, `x2 20` | move one X cart alone |
| `pen up`, `pen down` | lift or lower the pen |
| `where`, `sensors` | show positions and sensor state |
| `home`, `autohome` | set 0 here, or find 0 with the sensors |
| `set left/right/top/bottom/penup/pendown` | save a calibration point |
| `cal`, `corners` | show calibration, visit the four corners |
| `plot file.csv` | draw a CSV |
| `quit` | disconnect |

To try it without the robot, run `python3 plotter.py --sim`.

## CSV format

One row per point: `x,y,pen`. `x` and `y` run from 0 to 1 (0,0 is the top-left of the paper). `pen` is 1 to draw while moving to that point and 0 to move there with the pen up.

## Troubleshooting

- **A cart moves the wrong way:** set `axis_direction=-1` in that hub's `hub_*.py` file and restart the hub.
- **"No file called …":** the CSV must be in the `plotter-py` folder, or give its full path.
- **"Operation not permitted":** macOS is blocking the terminal from the file. Give Terminal access under System Settings → Privacy & Security → Files and Folders.
- **The two X carts drift apart:** run `autohome` to re-sync them.
