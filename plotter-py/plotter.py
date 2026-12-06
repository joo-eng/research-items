"""
plotter.py  -  runs on your MAC and controls the three hubs over Bluetooth
=============================================================================
    python3 plotter.py           talk to the real hubs
    python3 plotter.py --sim     pretend hubs (no robot needed), to practise

Then type commands (type "help" to see them). The usual order:
    1. calibrate once:  move with x / y, then "set left", "set right", ...
    2. plot:            plot my-drawing.csv

The hubs only turn motors to angles. This file does all the thinking:
    CSV dot (x, y from 0 to 1)  ->  motor degrees for each hub  ->  MOVE messages
and it waits until all three hubs answer before going to the next dot.
"""

import asyncio
import csv
import json
import os
import sys
import threading

# ---------------------------------------------------------------------------
# SETTINGS you can change
# ---------------------------------------------------------------------------
X_SPEED = 700            # degrees per second, the two X carts
Y_SPEED = 400            # degrees per second, the Y cart
PEN_SPEED = 300          # degrees per second, pen motor
MIN_SPEED = 100          # never slower (slow LEGO motors stall, especially with the pen down)
STRAIGHT_LINES = True    # slow one axis down so diagonal lines come out straight
SKIP_DOTS_CLOSER_THAN = 6   # degrees: drawing dots this close to the last one are skipped (fewer stops)
CLOSE_ENOUGH = 20        # degrees: a hub that says STUCK this close to its target counts as arrived
ALREADY_THERE = 8        # degrees: a cart this close to its target isn't sent a move at all
CART_GAP_WARNING = 40    # degrees: warn if the two X carts get this far apart

# Auto-home: each cart drives slowly toward home until it bumps into a stop.
AUTO_HOME_DIRECTION = {"X1": -1, "X2": -1, "Y": -1}   # -1 = home is toward smaller numbers (the usual case)
SEEK_SPEED = 200         # degrees per second while looking for home (the X end sensor stops it)
SEEK_MAX = 5000          # give up after driving this far without bumping into anything
BACK_OFF = 30            # after the bump, back off this many degrees; that spot becomes 0
AUTO_HOME_BEFORE_PLOT = True   # if you calibrated after an autohome, plot runs one first

HUB_NAMES = {"X1": "PlotX1", "X2": "PlotX2", "Y": "PlotY"}    # must match hub_x1.py, hub_x2.py, hub_y.py
CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")

# spikecomm's Bluetooth "UART" (the same IDs every spikecomm hub uses)
TO_HUB = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TO_MAC = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


class PlotError(Exception):
    """Something went wrong that the person should hear about."""


# ---------------------------------------------------------------------------
# CALIBRATION: motor degrees (from home) at each paper edge, and the pen angles.
# Saved in calibration.json so you only do it once.
# ---------------------------------------------------------------------------
DEFAULT_CAL = {"x_left": None, "x_right": None, "y_top": None, "y_bottom": None,
               "pen_up": 0, "pen_down": None,
               "home_mode": None}     # "auto" or "manual": which kind of home the edges were measured from


def load_cal():
    cal = dict(DEFAULT_CAL)
    try:
        with open(CAL_FILE) as f:
            cal.update(json.load(f))
    except (OSError, ValueError):
        pass
    return cal


def save_cal(cal):
    with open(CAL_FILE, "w") as f:
        json.dump(cal, f, indent=2)


def missing_cal(cal):
    """Names of the calibration numbers that haven't been set yet."""
    return [k for k in ("x_left", "x_right", "y_top", "y_bottom", "pen_down") if cal[k] is None]


# ---------------------------------------------------------------------------
# LINKS: how the Mac sends a line of text to one hub and gets lines back.
# BleLink = a real hub over Bluetooth.  SimLink = a pretend hub (--sim).
# Both put every answer line in .replies (a queue).
# ---------------------------------------------------------------------------
class BleLink:
    def __init__(self, name):
        self.name = name
        self.replies = asyncio.Queue()
        self.client = None
        self.buffer = bytearray()

    async def connect(self):
        from bleak import BleakClient, BleakScanner     # pip install bleak
        print(f"  looking for {self.name} ...")
        device = await BleakScanner.find_device_by_name(self.name, timeout=20)
        if device is None:
            raise PlotError(f"Can't find {self.name}. Is its program running (the hub screen shows its letter)?")
        self.client = BleakClient(device, disconnected_callback=lambda _: self.replies.put_nowait("LOST"))
        await self.client.connect()
        await self.client.start_notify(TO_MAC, self._on_data)

    def _on_data(self, _, data):
        # An answer can arrive in pieces: collect until "\n".
        self.buffer.extend(data)
        while b"\n" in self.buffer:
            i = self.buffer.index(b"\n")
            line = bytes(self.buffer[:i]).decode(errors="replace").strip("\r\x00 ")
            del self.buffer[:i + 1]
            if line:
                self.replies.put_nowait(line)

    async def send(self, text):
        if not (self.client and self.client.is_connected):
            raise PlotError(f"{self.name} is not connected")
        data = (text + "\n").encode()
        for i in range(0, len(data), 20):               # spikecomm takes 20 bytes at a time
            await self.client.write_gatt_char(TO_HUB, data[i:i + 20], response=True)

    async def close(self):
        if self.client and self.client.is_connected:
            await self.client.disconnect()


class SimLink:
    """A pretend hub that answers exactly like plotbot.py (moves 5x faster).
    Pretend robot: walls behind home, and on X2 two end sensors (like D and F)."""
    SPEEDUP = 5
    STEP = 0.01                    # seconds per simulation step
    OVERSHOOT = 15                 # degrees a self-stopping cart rolls past the sensor press

    def __init__(self, name):
        self.name = name
        self.replies = asyncio.Queue()
        self.pos = 0.0
        self.pen = 0.0
        self.task = None
        self.wall = {"PlotX1": -45, "PlotX2": -60, "PlotY": -35}.get(name, -50)   # pretend wall behind home
        self.has_sensors = name in ("PlotX2", "PlotY")
        self.stops_itself = name == "PlotY"
        self.sensor_at = (-20, 2500) if name == "PlotX2" else (-15, 1800)   # pretend sensor spots
        self.blocked = 0

    def pressed(self):
        return self.has_sensors and (self.pos <= self.sensor_at[0] or self.pos >= self.sensor_at[1])

    async def connect(self):
        print(f"  (pretend) connected to {self.name}")

    async def send(self, text):
        parts = text.split(";")
        cmd = parts[0]
        if cmd != "WHERE" and self.task:
            self.task.cancel()
            self.task = None
        if self.blocked and not self.pressed():
            self.blocked = 0
        if cmd == "HELLO":
            self.replies.put_nowait("HI;" + self.name)
        elif cmd == "MOVE":
            target = float(parts[1])
            direction = 1 if target > self.pos else -1
            if self.pressed() and self.blocked == direction:
                self.replies.put_nowait(f"LIMIT;{round(self.pos)}")
            else:
                self.task = asyncio.create_task(self._drive(direction, abs(float(parts[2])), target, None))
        elif cmd == "PEN" and self.name.endswith("Y"):
            self.task = asyncio.create_task(self._pen(float(parts[1]), abs(float(parts[2]))))
        elif cmd == "PEN":
            self.replies.put_nowait("ERR;this hub has no pen")
        elif cmd == "SEEK":
            direction = 1 if float(parts[1]) > 0 else -1
            if self.pressed() and self.blocked == direction:
                self.replies.put_nowait(f"SENSOR;{round(self.pos)}")
            else:
                self.task = asyncio.create_task(self._drive(direction, abs(float(parts[2])), None, float(parts[3])))
        elif cmd == "HOME":
            self.wall -= self.pos      # the walls and sensors don't move, the numbers do
            self.sensor_at = (self.sensor_at[0] - self.pos, self.sensor_at[1] - self.pos)
            self.pos = 0
            if not (len(parts) > 1 and parts[1] == "axis"):
                self.pen = 0
            self.replies.put_nowait("DONE;0")
        elif cmd == "WHERE":
            self.replies.put_nowait(f"POS;{round(self.pos)};{round(self.pen)};{'pressed' if self.pressed() else 'none'}")
        elif cmd == "STOP":
            self.replies.put_nowait(f"STOPPED;{round(self.pos)}")
        else:
            self.replies.put_nowait("ERR;unknown " + cmd)

    async def _drive(self, direction, speed, target, most):
        """MOVE (target given) or SEEK (most given), step by step, like the real hub."""
        speed = max(100 if target is not None else 30, min(1000, speed))
        start, was_pressed, told_mac = self.pos, self.pressed(), None
        while True:
            step = speed * self.STEP * self.SPEEDUP
            if target is not None and told_mac is None and abs(target - self.pos) <= step:
                self.pos = target
                self.replies.put_nowait(f"DONE;{round(self.pos)}")
                return
            self.pos += step * direction
            if self.pos < self.wall:           # ran into the wall behind home
                self.pos = self.wall
                if told_mac is None:
                    self.replies.put_nowait(f"FOUND;{round(self.pos)}" if target is None else f"STUCK;{round(self.pos)}")
                return
            if told_mac is not None:           # sensor was pressed: keep going until STOP
                if target is not None and abs(target - self.pos) <= step:
                    self.pos = target
                    return
                told_mac += self.STEP
            elif self.has_sensors:
                now = self.pressed()
                if (now and not was_pressed) or (now and was_pressed and abs(self.pos - start) > 40):
                    self.blocked = direction
                    if self.stops_itself:
                        self.pos += self.OVERSHOOT * direction   # a real cart rolls a bit past the press
                        self.replies.put_nowait(f"SENSOR;{round(self.pos)}")
                        return
                    self.replies.put_nowait(f"SENSOR;{round(self.pos)}")
                    told_mac = 0.0
                was_pressed = now
            if most is not None and told_mac is None and abs(self.pos - start) >= most:
                self.replies.put_nowait(f"NOTFOUND;{round(self.pos)}")
                return
            await asyncio.sleep(self.STEP)

    async def _pen(self, target, speed):
        await asyncio.sleep(abs(target - self.pen) / max(100, speed) / self.SPEEDUP)
        self.pen = target
        self.replies.put_nowait(f"DONE;{round(target)}")

    async def close(self):
        pass


# ---------------------------------------------------------------------------
# HUB: one hub, as the rest of this file sees it.
# ---------------------------------------------------------------------------
class Hub:
    show_messages = False          # "messages on" prints every line sent and received

    def __init__(self, short, link):
        self.short = short         # "X1", "X2" or "Y"
        self.link = link
        self.pos = 0               # wheel motor degrees from home (last we heard)
        self.pen = 0               # pen motor degrees from home (hub Y)
        self.sensor = "none"       # end sensors (hub X2): "pressed" or "none"

    async def ask(self, text, timeout=10.0):
        """Send one command and wait for its answer. Returns the answer split at ';'."""
        while not self.link.replies.empty():          # throw away any old, late answers
            self.link.replies.get_nowait()
        if Hub.show_messages:
            print(f"    -> {self.short}  {text}")
        await self.link.send(text)
        try:
            line = await asyncio.wait_for(self.link.replies.get(), timeout)
        except asyncio.TimeoutError:
            raise PlotError(f"Hub {self.short} didn't answer '{text}' within {timeout:.0f} s")
        if Hub.show_messages:
            print(f"    <- {self.short}  {line}")
        parts = line.split(";")
        if parts[0] == "LOST":
            raise PlotError(f"Hub {self.short} disconnected")
        if parts[0] == "ERR":
            raise PlotError(f"Hub {self.short} said: {line}")
        return parts


# ---------------------------------------------------------------------------
# ROBOT: everything the plotter can do.
# ---------------------------------------------------------------------------
class Robot:
    def __init__(self, hubs, cal):
        self.hubs = hubs           # {"X1": Hub, "X2": Hub, "Y": Hub}
        self.cal = cal
        self.pen_is_down = None    # None = not sure
        self.home_mode = "start"   # how 0,0 was set this time: "start" (tape mark), "manual" or "auto"
        self.x_blocked = 0         # direction the X carts were going when an end sensor stopped them

    # ---- basic moves ----
    async def where(self):
        for short, hub in self.hubs.items():
            answer = await hub.ask("WHERE")
            hub.pos = int(answer[1])
            hub.pen = int(answer[2])
            hub.sensor = answer[3] if len(answer) > 3 else "none"

    async def stop_x_together(self, still_moving):
        """An end sensor was pressed: send STOP to BOTH X carts at the same moment.
        still_moving = X hubs whose MOVE/SEEK hasn't answered yet: their answer will be STOPPED."""
        jobs = []
        for k in ("X1", "X2"):
            if k in still_moving:
                jobs.append(self.hubs[k].link.send("STOP"))       # its waiting ask() gets "STOPPED"
            else:
                jobs.append(self.hubs[k].ask("STOP", 3))
        results = await asyncio.gather(*jobs, return_exceptions=True)
        for k, r in zip(("X1", "X2"), results):
            if isinstance(r, list) and r[0] == "STOPPED":
                self.hubs[k].pos = int(r[1])

    async def line_up_x(self):
        """After a sensor stop, move X1 to exactly where X2 is, so the carts stay together."""
        gap = self.hubs["X1"].pos - self.hubs["X2"].pos
        if abs(gap) > 10:
            print(f"    lining X1 back up with X2 ({gap:+}°)")
            answer = await self.hubs["X1"].ask(f"MOVE;{self.hubs['X2'].pos};{MIN_SPEED * 2}", 10)
            self.hubs["X1"].pos = int(answer[1])

    async def send_together(self, commands, timeout, x_direction=0):
        """commands = {"X1": "MOVE;...", ...}: send them all at once, wait for every answer.
        If an X cart reports an end sensor (SENSOR), stop both X carts together right away.
        Returns ({hub: answer or error}, sensor_was_pressed)."""
        tasks = {k: asyncio.create_task(self.hubs[k].ask(text, timeout)) for k, text in commands.items()}
        answers, sensor = {}, False
        pending = set(tasks.values())
        while pending:
            done, pending = await asyncio.wait(pending, return_when=asyncio.FIRST_COMPLETED)
            for k, task in tasks.items():
                if task in done and k not in answers:
                    try:
                        answers[k] = task.result()
                    except Exception as e:
                        answers[k] = e
                    if isinstance(answers[k], list) and answers[k][0] in ("SENSOR", "LIMIT") \
                            and k in ("X1", "X2") and not sensor:     # Y handles its own sensors
                        sensor = True
                        self.hubs[k].pos = int(answers[k][1])
                        if x_direction:
                            self.x_blocked = x_direction
                        await self.stop_x_together([x for x in ("X1", "X2") if x in tasks and not tasks[x].done()])
        for k, answer in answers.items():          # keep our idea of where each cart is up to date
            if isinstance(answer, list) and len(answer) > 1 and answer[0] != "HI":
                try:
                    self.hubs[k].pos = int(answer[1])
                except ValueError:
                    pass
        if sensor:
            await self.line_up_x()
        return answers, sensor

    async def move(self, targets, straight=False):
        """targets = {"X1": degrees, ...} (any of the hubs). Waits until all are there."""
        # A cart that's already there gets no MOVE at all. (Otherwise a "move" of 0° toward a
        # pressed end sensor would be refused, even though the cart doesn't need to go anywhere.)
        targets = {k: t for k, t in targets.items() if abs(t - self.hubs[k].pos) > ALREADY_THERE}
        if not targets:
            return
        top = {k: X_SPEED if k.startswith("X") else Y_SPEED for k in targets}
        dist = {k: abs(t - self.hubs[k].pos) for k, t in targets.items()}
        seconds = max(dist[k] / top[k] for k in targets)
        speeds = {}
        for k in targets:
            speed = dist[k] / seconds if (straight and seconds > 0) else top[k]
            speeds[k] = round(max(MIN_SPEED, min(top[k], speed)))
        timeout = 6 + 2 * max(dist[k] / speeds[k] for k in targets)

        # Going further into an end sensor that's still pressed? Don't move either cart.
        x_direction = 0
        if "X2" in targets or "X1" in targets:
            ref = "X2" if "X2" in targets else "X1"
            x_direction = 1 if targets[ref] > self.hubs[ref].pos else -1
            if self.x_blocked and x_direction == self.x_blocked:
                await self.where()
                if self.hubs["X2"].sensor == "pressed":
                    raise PlotError("The X carts are pressing an end sensor: they can't go further that way. "
                                    "Drive back the other way.")
                self.x_blocked = 0

        answers, sensor = await self.send_together(
            {k: f"MOVE;{round(targets[k])};{speeds[k]}" for k in targets}, timeout, x_direction)

        problems = []
        for k, answer in answers.items():
            if isinstance(answer, Exception):
                problems.append(str(answer))
                continue
            if answer[0] in ("DONE", "STUCK", "STOPPED", "LIMIT", "SENSOR"):
                self.hubs[k].pos = int(answer[1])
            if answer[0] == "STUCK" and abs(self.hubs[k].pos - targets[k]) > CLOSE_ENOUGH:
                problems.append(f"Hub {k} got stuck at {self.hubs[k].pos}° (wanted {round(targets[k])}°)")
            if answer[0] == "LIMIT" and k == "Y":
                problems.append("Y is pressing an end sensor: it can't go further that way. Drive back the other way.")
            elif answer[0] == "LIMIT":
                problems.append("The X carts are pressing an end sensor: they can't go further that way. Drive back the other way.")
            if answer[0] == "SENSOR" and k == "Y":
                problems.append(f"Y end sensor pressed at {self.hubs['Y'].pos}°: Y stopped. Drive back the other way.")
        if sensor:
            problems.insert(0, f"End sensor pressed at X1 {self.hubs['X1'].pos}° / X2 {self.hubs['X2'].pos}°: "
                               f"both X carts stopped together. Drive back the other way.")
        if problems:
            raise PlotError("; ".join(problems))
        if x_direction and self.x_blocked and x_direction != self.x_blocked:
            self.x_blocked = 0           # drove back away from the sensor

        gap = abs(self.hubs["X1"].pos - self.hubs["X2"].pos)
        if gap > CART_GAP_WARNING:
            print(f"  ! The two X carts are {gap}° apart. One may be slipping (try: where, then x1 / x2 to line them up).")

    async def set_pen(self, down):
        if self.pen_is_down == down:
            return
        angle = self.cal["pen_down"] if down else self.cal["pen_up"]
        if angle is None:
            raise PlotError("Pen down isn't calibrated yet (move it with 'pen 10', then 'set pendown').")
        answer = await self.hubs["Y"].ask(f"PEN;{angle};{PEN_SPEED}", 6)
        self.hubs["Y"].pen = int(answer[1])
        self.pen_is_down = down

    async def stop_all(self):
        """Stop every motor and lift the pen. Never fails."""
        await asyncio.gather(*(h.ask("STOP", 3) for h in self.hubs.values()), return_exceptions=True)
        self.pen_is_down = None
        try:
            await self.set_pen(False)
        except Exception:
            pass

    async def autohome(self):
        """Each axis drives toward home until its end sensor is pressed, backs off a little,
        and that spot becomes 0. Both X carts go together (and stop together), then Y."""
        print("Auto-home: lifting the pen ...")
        self.pen_is_down = None
        await self.set_pen(False)
        for group in (["X1", "X2"], ["Y"]):
            print(f"  {' and '.join(group)}: driving slowly toward home ...")
            answers, sensor = await self.send_together(
                {k: f"SEEK;{AUTO_HOME_DIRECTION[k]};{SEEK_SPEED};{SEEK_MAX}" for k in group},
                SEEK_MAX / SEEK_SPEED + 10, AUTO_HOME_DIRECTION[group[0]] if group[0] != "Y" else 0)
            problems = []
            for k, answer in answers.items():
                if isinstance(answer, Exception):
                    problems.append(str(answer))
                    continue
                self.hubs[k].pos = int(answer[1])
                if answer[0] == "NOTFOUND":
                    problems.append(f"Hub {k} drove {SEEK_MAX}° and never reached home "
                                    f"(no sensor or stop? wheels spinning? AUTO_HOME_DIRECTION wrong?)")
            if problems:
                raise PlotError("; ".join(problems) + ". Use the manual 'home' instead.")
            if sensor:
                print("    end sensor pressed: both X carts stopped together")
            if group == ["Y"] and isinstance(answers.get("Y"), list) and answers["Y"][0] == "SENSOR":
                print("    Y end sensor pressed: Y stopped")
            # Back off until the sensor is really released, so 0 is never on a pressed sensor.
            watch = "Y" if group == ["Y"] else "X2"
            for _ in range(8):
                await self.move({k: self.hubs[k].pos - AUTO_HOME_DIRECTION[k] * BACK_OFF for k in group})
                await self.where()
                if self.hubs[watch].sensor != "pressed":
                    break
            else:
                raise PlotError(f"Backed {' and '.join(group)} off {8 * BACK_OFF}° and the end sensor is still "
                                f"pressed. Is something stuck against it?")
            await asyncio.gather(*(self.hubs[k].ask("HOME;axis") for k in group))
            for k in group:
                self.hubs[k].pos = 0
        self.home_mode = "auto"
        print("  Auto-home done: this spot is 0,0.")

    # ---- drawing ----
    def to_degrees(self, x, y):
        """A dot on the paper (x, y from 0 to 1) -> where each hub's motor must be."""
        c = self.cal
        dx = c["x_left"] + x * (c["x_right"] - c["x_left"])
        dy = c["y_top"] + y * (c["y_bottom"] - c["y_top"])
        return {"X1": dx, "X2": dx, "Y": dy}

    async def go(self, x, y, pen_down):
        await self.set_pen(pen_down)
        await self.move(self.to_degrees(x, y), straight=pen_down and STRAIGHT_LINES)

    async def plot(self, path, ask_user):
        missing = missing_cal(self.cal)
        if missing:
            raise PlotError("Calibrate first. Still missing: " + ", ".join(missing) + "  (type 'help')")
        dots = read_csv(path)
        if AUTO_HOME_BEFORE_PLOT and self.cal.get("home_mode") == "auto":
            await self.autohome()             # start every drawing from a fresh, exact home
        print(f"Plotting {len(dots)} dots from {path}. Press Ctrl+C to stop everything.")
        await self.where()
        self.pen_is_down = None
        skipped = 0
        i = 0
        while i < len(dots):
            x, y, p = dots[i]
            down = p == 1 and i > 0                  # always travel to the first dot with the pen up
            targets = self.to_degrees(x, y)
            if down and all(abs(targets[k] - self.hubs[k].pos) < SKIP_DOTS_CLOSER_THAN for k in targets):
                skipped += 1                          # too close to matter: skip it
                i += 1
                continue
            try:
                await self.go(x, y, down)
            except PlotError as e:
                print(f"\n  ✖ Dot {i + 1}: {e}")
                await self.stop_all()
                choice = await ask_user("  Fix it, then type r = retry this dot, s = skip it, q = quit: ")
                if choice.startswith("q"):
                    print("Stopped.")
                    return
                if choice.startswith("s"):
                    i += 1
                await self.where()                    # it may have been moved by hand
                continue
            i += 1
            if i % 10 == 0 or i == len(dots):
                print(f"  {i}/{len(dots)} dots done")
        await self.set_pen(False)
        await self.go(0, 0, False)            # park at the paper's top-left corner (safely inside)
        print(f"Finished! ({skipped} dots were too close together and skipped.)")


def read_csv(path):
    """Rows of x,y,pen with x and y from 0 to 1. The header and empty rows are skipped."""
    path = os.path.expanduser(path.strip().strip("'\""))   # allow ~/Downloads/... and dragged-in paths
    here = os.path.dirname(os.path.abspath(__file__))       # the folder plotter.py is in
    if not os.path.exists(path) and os.path.exists(os.path.join(here, path)):
        path = os.path.join(here, path)                     # found it next to plotter.py
    if not os.path.exists(path):
        csvs = sorted(n for n in os.listdir(here) if n.lower().endswith(".csv"))
        raise PlotError(f"No file called {path}. CSV files in {here}: "
                        f"{', '.join(csvs) if csvs else '(none)'}. "
                        f"Put the CSV there, or type its full path, like ~/Downloads/robot-drawing.csv")
    dots = []
    try:
        f = open(path, newline="")
    except OSError as e:
        raise PlotError(f"Can't open {path} ({e.strerror}). Move it into the plotter-py folder with Finder.")
    with f:
        for row in csv.reader(f):
            try:
                x, y = float(row[0]), float(row[1])
            except (ValueError, IndexError):
                continue
            p = 1 if len(row) < 3 or row[2].strip() in ("1", "1.0") else 0
            if not (0 <= x <= 1 and 0 <= y <= 1):
                raise PlotError(f"Dot ({x}, {y}) is outside 0..1. Save the CSV from the XY Plotter page.")
            dots.append((x, y, p))
    if not dots:
        raise PlotError(f"{path} has no dots in it")
    return dots


# ---------------------------------------------------------------------------
# TYPED COMMANDS
# ---------------------------------------------------------------------------
HELP = """
Commands (degrees are motor degrees):
  where                 where every hub is
  sensors               are any end sensors pressed right now? (X: X2 D/F, Y: C/E)
  x 100   y -50         move the pen right/left (x) or down/up (y) by that many degrees
  x1 20   x2 -20        move ONE X cart alone (to line the two carts up)
  pen up   pen down     lift / lower the pen (once calibrated)
  pen 10   pen -10      turn the pen motor a little (for calibrating)
  home                  manual home: "where the robot is now is 0" (pen must be UP)
  autohome              automatic home: the X carts drive back until their end sensor is
                        pressed (stopping together), then Y until its sensor is pressed;
                        each backs off a little and that spot becomes 0
  set left | set right | set top | set bottom | set penup | set pendown
                        remember where the pen is now as that edge / pen position
  cal                   show the calibration      cal reset   forget it and start over
  goto 0.5 0.5          go to a spot on the paper (0..1), pen up
  corners               visit the 4 paper corners, pen up (checks the calibration)
  plot file.csv         draw a CSV saved by the drawing page
  messages on|off       show every Bluetooth message
  quit                  stop and disconnect (Ctrl+C also stops everything)
Calibrate in this order: home OR autohome, then x/y to each edge + "set ...", then the pen.
(If you calibrate after an autohome, every plot starts with an autohome by itself.)
"""


async def run_command(robot, words, ask_user):
    cmd = words[0].lower()
    hubs = robot.hubs
    if cmd == "help":
        print(HELP)
    elif cmd == "where":
        await robot.where()
        print("  " + "   ".join(f"{k}: {h.pos}°" for k, h in hubs.items()) + f"   pen: {hubs['Y'].pen}°"
              + ("   (an X end sensor is pressed)" if hubs["X2"].sensor == "pressed" else "")
              + ("   (a Y end sensor is pressed)" if hubs["Y"].sensor == "pressed" else ""))
    elif cmd == "sensors":
        await robot.where()
        print(f"  X end sensors (X2, D/F): {hubs['X2'].sensor}")
        print(f"  Y end sensors (Y, C/E):  {hubs['Y'].sensor}")
    elif cmd in ("x", "y", "x1", "x2") and len(words) == 2:
        step = float(words[1])
        names = {"x": ["X1", "X2"], "y": ["Y"], "x1": ["X1"], "x2": ["X2"]}[cmd]
        await robot.move({k: hubs[k].pos + step for k in names})
        print("  " + "   ".join(f"{k}: {hubs[k].pos}°" for k in names))
    elif cmd == "pen" and len(words) == 2:
        if words[1] in ("up", "down"):
            robot.pen_is_down = None
            await robot.set_pen(words[1] == "down")
        else:
            robot.pen_is_down = None
            answer = await hubs["Y"].ask(f"PEN;{hubs['Y'].pen + float(words[1])};{PEN_SPEED}", 6)
            hubs["Y"].pen = int(answer[1])
        print(f"  pen motor: {hubs['Y'].pen}°")
    elif cmd == "home":
        await asyncio.gather(*(h.ask("HOME") for h in hubs.values()))
        for h in hubs.values():
            h.pos = h.pen = 0
        robot.pen_is_down = False
        robot.home_mode = "manual"
        print("  Home set: everything is 0 now.")
    elif cmd == "autohome":
        await robot.autohome()
    elif cmd == "set" and len(words) == 2:
        await robot.where()
        what = words[1].lower()
        x_now = round((hubs["X1"].pos + hubs["X2"].pos) / 2)
        keys = {"left": ("x_left", x_now), "right": ("x_right", x_now),
                "top": ("y_top", hubs["Y"].pos), "bottom": ("y_bottom", hubs["Y"].pos),
                "penup": ("pen_up", hubs["Y"].pen), "pendown": ("pen_down", hubs["Y"].pen)}
        if what not in keys:
            raise PlotError("Use: set left / right / top / bottom / penup / pendown")
        key, value = keys[what]
        if key in ("x_left", "x_right", "y_top", "y_bottom"):
            mode = "auto" if robot.home_mode == "auto" else "manual"
            others = [k for k in ("x_left", "x_right", "y_top", "y_bottom") if k != key and robot.cal[k] is not None]
            if others and robot.cal.get("home_mode") not in (None, mode):
                print(f"  ! Your other edges were measured from the {robot.cal['home_mode']} home, this one from "
                      f"the {mode} home. Set all four edges again (or 'cal reset').")
            robot.cal["home_mode"] = mode
        robot.cal[key] = value
        save_cal(robot.cal)
        print(f"  {key} = {value}°  (saved)")
        if what in ("left", "right") and abs(hubs["X1"].pos - hubs["X2"].pos) > 10:
            print(f"  ! X1 is at {hubs['X1'].pos}° and X2 at {hubs['X2'].pos}°: line the carts up and set it again.")
    elif cmd == "cal" and len(words) == 2 and words[1] == "reset":
        robot.cal.clear()
        robot.cal.update(DEFAULT_CAL)
        save_cal(robot.cal)
        print("  Calibration cleared.")
    elif cmd == "cal":
        for k, v in robot.cal.items():
            if k == "home_mode":
                print(f"  {k:9} {v or 'not set'}")
            else:
                print(f"  {k:9} {'not set' if v is None else str(v) + '°'}")
    elif cmd == "goto" and len(words) == 3:
        if any(robot.cal[k] is None for k in ("x_left", "x_right", "y_top", "y_bottom")):
            raise PlotError("Set the four edges first (type 'help').")
        await robot.go(min(1, max(0, float(words[1]))), min(1, max(0, float(words[2]))), False)
        print("  there")
    elif cmd == "corners":
        if any(robot.cal[k] is None for k in ("x_left", "x_right", "y_top", "y_bottom")):
            raise PlotError("Set the four edges first (type 'help').")
        for x, y in [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]:
            print(f"  corner {x}, {y}")
            await robot.go(x, y, False)
    elif cmd == "plot" and len(words) >= 2:
        await robot.plot(" ".join(words[1:]), ask_user)
    elif cmd == "messages" and len(words) == 2:
        Hub.show_messages = words[1] == "on"
    else:
        print("  I don't know that command. Type 'help'.")


# ---------------------------------------------------------------------------
# START
# ---------------------------------------------------------------------------
def start_keyboard(loop, lines):
    """Read typed lines in the background, so Bluetooth keeps working while we wait."""
    def reader():
        for line in sys.stdin:
            loop.call_soon_threadsafe(lines.put_nowait, line.strip())
        loop.call_soon_threadsafe(lines.put_nowait, "quit")
    threading.Thread(target=reader, daemon=True).start()


async def main():
    simulate = "--sim" in sys.argv
    lines = asyncio.Queue()
    start_keyboard(asyncio.get_running_loop(), lines)

    async def ask_user(prompt):
        print(prompt, end="", flush=True)
        return (await lines.get()).lower()

    print("Connecting to the hubs" + (" (pretend hubs)" if simulate else "") + " ...")
    hubs = {}
    try:
        for short, name in HUB_NAMES.items():
            link = SimLink(name) if simulate else BleLink(name)
            await link.connect()
            hubs[short] = Hub(short, link)
            answer = await hubs[short].ask("HELLO")
            print(f"  {short} says {';'.join(answer)}")
        robot = Robot(hubs, load_cal())
        await robot.where()
        if missing_cal(robot.cal):
            print("\nNot calibrated yet. Type 'help' to see how.")
        print("\nReady. Type a command ('help' for the list).")
        while True:
            text = await ask_user("> ")
            if not text:
                continue
            if text in ("quit", "exit", "q"):
                break
            try:
                await run_command(robot, text.split(), ask_user)
            except PlotError as e:
                print(f"  ✖ {e}")
                await robot.stop_all()
            except (ValueError, IndexError):
                print("  That command needs a number. Type 'help'.")
    except PlotError as e:
        print(f"✖ {e}")
    finally:
        # Ctrl+C, quit or a crash: stop everything, lift the pen, disconnect.
        if len(hubs) == 3:
            await Robot(hubs, load_cal()).stop_all()
        for hub in hubs.values():
            try:
                await hub.link.close()
            except Exception:
                pass
        print("Disconnected. Bye!")

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nStopped.")