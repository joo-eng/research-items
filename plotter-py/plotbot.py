import time
import force_sensor
import motor
from hub import light_matrix
from spikecomm import Peripheral

TOLERANCE = 8
STUCK_MS = 2500
MIN_SPEED = 100
MAX_SPEED = 1000
BUMP_MS = 300
DRIVE_INTO_SENSOR = 40

class Move:
    def __init__(self, kind, target, direction, start, was_pressed, limit=None):
        self.kind = kind # "axis", "pen" or "seek"
        self.target = target
        self.dir = direction # 1 or -1
        self.start = start # initial pos
        self.was_pressed = was_pressed
        self.limit = limit
        self.last = start # last pos seen
        self.since = time.ticks_ms()
        self.began = self.since

class PlotBot:
    def __init__(self, name, axis_port, axis_direction=1, pen_port=None, sensors=(), sensor_stops_me=False):
        self.name = name
        self.axis_port = axis_port
        self.pen_port = pen_port # None: X1, X2, Not None: Y
        self.axis_direction = axis_direction # 1, or -1
        self.home_axis = motor.relative_position(axis_port)
        self.home_pen = motor.relative_position(pen_port) if pen_port is not None else 0
        self.sensors = sensors
        self.sensor_stops_me = sensor_stops_me
        self.job = None
        self.blocked = 0
        self.inbox = []
        self.link = None

    def axis_pos(self):
        return (motor.relative_position(self.axis_port) - self.home_axis) * self.axis_direction

    def pen_pos(self):
        if self.pen_port is None:
            return 0
        return motor.relative_position(self.pen_port) - self.home_pen

    def stop_all(self):
        motor.stop(self.axis_port, stop=motor.HOLD)
        if self.pen_port is not None:
            motor.stop(self.pen_port, stop=motor.HOLD)

    def pressed(self):
        for c in self.sensors:
            try:
                if force_sensor.pressed(c):
                    return True
            except OSError:
                pass
        return False

    def start_move(self, kind, target, speed):
        speed = max(MIN_SPEED, min(MAX_SPEED, abs(int(speed))))
        target = int(target)
        if kind == "axis":
            pos = self.axis_pos()
            direction = 1 if target > pos else -1
            if self.blocked == direction and self.pressed():
                self.job = None
                self.link.send("LIMIT;" + str(pos))
                return
            self.job = Move("axis", target, direction, pos, self.pressed())
            motor_port = self.axis_port
            degrees = (target - pos) * self.axis_direction
        else:
            pos = self.pen_pos()
            self.job = Move("pen", target, 0, pos, False)
            motor_port = self.pen_port
            degrees = target - pos
        if degrees != 0:
            motor.run_for_degrees(motor_port, degrees, speed, stop=motor.HOLD)

    def start_seek(self, direction, speed, max_degrees):
        speed = max(30, min(MAX_SPEED, abs(int(speed))))
        direction = 1 if direction > 0 else -1
        pos = self.axis_pos()
        if self.blocked == direction and self.pressed():   # already sitting on the sensor
            self.link.send("SENSOR;" + str(pos))
            return
        self.job = Move("seek", None, direction, pos, self.pressed(), limit=abs(max_degrees))
        motor.run(self.axis_port, int(speed * direction * self.axis_direction))

    def sensor_hit(self, pos):
        if not self.sensors:
            return False
        job = self.job
        pressed_now = self.pressed()
        hit = pressed_now and (not job.was_pressed or abs(pos - job.start) > DRIVE_INTO_SENSOR)
        job.was_pressed = pressed_now
        if not hit:
            return False

        self.job = None
        self.blocked = job.dir
        if self.sensor_stops_me:
            motor.stop(self.axis_port, stop=motor.BRAKE)
            pos = self.axis_pos()
        self.link.send("SENSOR;" + str(pos))
        return True

    def check(self):
        job = self.job
        if job is None:
            return
        pos = self.pen_pos() if job.kind == "pen" else self.axis_pos()
        if job.kind != "pen" and self.sensor_hit(pos):
            return
        if job.kind == "seek":
            self.check_seek(job, pos)
        else:
            self.check_move(job, pos)

    def moved(self, job, pos):
        if abs(pos - job.last) > 1:
            job.last = pos
            job.since = time.ticks_ms()
            return True
        return False

    def stalled_for(self, job):
        return time.ticks_diff(time.ticks_ms(), job.since)

    def check_move(self, job, pos):
        if abs(pos - job.target) <= TOLERANCE:
            self.job = None
            self.link.send("DONE;" + str(pos))
            return
        if self.moved(job, pos):
            return
        if self.stalled_for(job) > STUCK_MS:
            self.job = None
            self.stop_all()
            answer = "DONE" if job.kind == "pen" else "STUCK"
            self.link.send(answer + ";" + str(pos))

    def check_seek(self, job, pos):
        if abs(pos - job.start) >= job.limit:
            self.job = None
            motor.stop(self.axis_port, stop=motor.BRAKE)
            self.link.send("NOTFOUND;" + str(pos))
            return
        if self.moved(job, pos):
            return
        running_for = time.ticks_diff(time.ticks_ms(), job.began)
        if self.stalled_for(job) > BUMP_MS and running_for > 2 * BUMP_MS:
            self.job = None
            motor.stop(self.axis_port, stop=motor.BRAKE)
            self.link.send("FOUND;" + str(pos))

    def check_sensors(self):
        if self.blocked and not self.pressed():
            self.blocked = 0

    def on_message(self, msg):
        if len(self.inbox) < 20:
            self.inbox.append(msg)

    def on_disconnect(self, handle):
        self.inbox.clear()
        self.inbox.append("LOST")

    def handle(self, msg):
        parts = msg.strip().split(";")
        cmd = parts[0]
        if cmd == "HELLO":
            self.link.send("HI;" + self.name)
        elif cmd == "MOVE":
            self.start_move("axis", float(parts[1]), float(parts[2]))
        elif cmd == "PEN":
            if self.pen_port is None:
                self.link.send("ERR;this hub has no pen")
            else:
                self.start_move("pen", float(parts[1]), float(parts[2]))
        elif cmd == "HOME":
            self.job = None
            self.stop_all()
            self.home_axis = motor.relative_position(self.axis_port)
            wheels_only = len(parts) > 1 and parts[1] == "axis"
            if self.pen_port is not None and not wheels_only:
                self.home_pen = motor.relative_position(self.pen_port)
            self.link.send("DONE;0")
        elif cmd == "SEEK":
            self.start_seek(float(parts[1]), float(parts[2]), float(parts[3]))
        elif cmd == "WHERE":
            sensor = "pressed" if self.pressed() else "none"
            self.link.send("POS;" + str(self.axis_pos()) + ";" + str(self.pen_pos()) + ";" + sensor)
        elif cmd == "STOP":
            self.job = None
            self.stop_all()
            self.link.send("STOPPED;" + str(self.axis_pos()))
        elif cmd == "LOST":
            self.job = None
            self.stop_all()
            if self.pen_port is not None and self.pen_pos() != 0:
                motor.run_for_degrees(self.pen_port, -self.pen_pos(), 200)
            print("Laptop disconnected: motors stopped. Waiting ...")
            light_matrix.write(self.name[-1])
        else:
            self.link.send("ERR;unknown " + cmd)

    def run(self):
        self.link = Peripheral(self.name)
        self.link.listen(self.on_message)
        self.link.on_disconnect(self.on_disconnect)
        self.link.advertise()
        self.stop_all()
        light_matrix.write(self.name[-1])
        print(self.name, "ready. Waiting for the laptop ...")
        try:
            while True:
                while self.inbox:
                    msg = self.inbox.pop(0)
                    try:
                        self.handle(msg)
                    except Exception as e:
                        print("error with", msg, ":", e)
                        self.link.send("ERR;" + str(e))
                self.check()
                self.check_sensors()
                time.sleep_ms(10)
        finally:
            self.stop_all()
            light_matrix.clear()