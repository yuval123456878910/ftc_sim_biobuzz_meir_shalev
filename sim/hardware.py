"""FTC SDK look-alike classes. Robot code imports these through `from ftc import *`.

Names follow the Java SDK (camelCase) so code can be ported back and forth easily.
"""
import math
import time as _time


class OpModeStopped(BaseException):
    """Raised inside an OpMode thread that ignored a stop request for too long."""


# --------------------------------------------------------------------------- units
class DistanceUnit:
    INCH, CM, MM, METER = "INCH", "CM", "MM", "METER"
    _per_inch = {"INCH": 1.0, "CM": 2.54, "MM": 25.4, "METER": 0.0254}

    @staticmethod
    def from_inch(v, unit):
        return v * DistanceUnit._per_inch[unit]

    @staticmethod
    def to_inch(v, unit):
        return v / DistanceUnit._per_inch[unit]


class AngleUnit:
    DEGREES, RADIANS = "DEGREES", "RADIANS"

    @staticmethod
    def from_rad(v, unit):
        return math.degrees(v) if unit == AngleUnit.DEGREES else v

    @staticmethod
    def normalize(v, unit=None):
        if unit == AngleUnit.RADIANS:
            return (v + math.pi) % (2 * math.pi) - math.pi
        return (v + 180.0) % 360.0 - 180.0


class Range:
    @staticmethod
    def clip(v, lo, hi):
        return max(lo, min(hi, v))

    @staticmethod
    def scale(n, x1, x2, y1, y2):
        return y1 + (n - x1) * (y2 - y1) / (x2 - x1)


class ElapsedTime:
    """Uses SIMULATION time, so it stays correct when the sim is paused or sped up."""
    _clock = staticmethod(lambda: _time.perf_counter())

    def __init__(self):
        self.reset()

    def reset(self):
        self._start = ElapsedTime._clock()

    def seconds(self):
        return ElapsedTime._clock() - self._start

    def milliseconds(self):
        return self.seconds() * 1000.0

    def time(self):
        return self.seconds()

    def __str__(self):
        return f"{self.seconds():.2f}s"


class Pose2D:
    def __init__(self, unit=DistanceUnit.INCH, x=0.0, y=0.0, angle_unit=AngleUnit.DEGREES, heading=0.0):
        self._x = DistanceUnit.to_inch(x, unit)
        self._y = DistanceUnit.to_inch(y, unit)
        self._h = math.radians(heading) if angle_unit == AngleUnit.DEGREES else heading

    def getX(self, unit=DistanceUnit.INCH):
        return DistanceUnit.from_inch(self._x, unit)

    def getY(self, unit=DistanceUnit.INCH):
        return DistanceUnit.from_inch(self._y, unit)

    def getHeading(self, unit=AngleUnit.DEGREES):
        return AngleUnit.from_rad(self._h, unit)

    def __repr__(self):
        return f"Pose2D(x={self._x:.1f}in, y={self._y:.1f}in, h={math.degrees(self._h):.1f}deg)"


# --------------------------------------------------------------------------- devices
class HardwareDevice:
    def __init__(self, ctx, name):
        self._ctx = ctx              # the OpModeContext: robot + world + stop flags
        self._name = name

    def getDeviceName(self):
        return self._name

    def _check(self):
        self._ctx.check_alive()

    @property
    def _robot(self):
        return self._ctx.robot

    @property
    def _world(self):
        return self._ctx.world


class DcMotorSimple(HardwareDevice):
    class Direction:
        FORWARD, REVERSE = "FORWARD", "REVERSE"


class DcMotor(DcMotorSimple):
    class RunMode:
        RUN_WITHOUT_ENCODER = "RUN_WITHOUT_ENCODER"
        RUN_USING_ENCODER = "RUN_USING_ENCODER"
        RUN_TO_POSITION = "RUN_TO_POSITION"
        STOP_AND_RESET_ENCODER = "STOP_AND_RESET_ENCODER"

    class ZeroPowerBehavior:
        BRAKE, FLOAT = "BRAKE", "FLOAT"

    Direction = DcMotorSimple.Direction

    @property
    def _m(self):
        return self._robot.motors[self._name]

    def setPower(self, p):
        self._check()
        if self._ctx.writes_enabled():
            self._m.power = float(Range.clip(p, -1.0, 1.0))
            self._m.target_velocity = None

    def getPower(self):
        return self._m.power

    def setDirection(self, d):
        self._check()
        self._m.direction = -1 if d == DcMotorSimple.Direction.REVERSE else 1

    def getDirection(self):
        return DcMotorSimple.Direction.REVERSE if self._m.direction < 0 else DcMotorSimple.Direction.FORWARD

    def setMode(self, mode):
        self._check()
        m = self._m
        if mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER:
            m.offset = m.raw_ticks
            m.power = 0.0
        m.mode = mode

    def getMode(self):
        return self._m.mode

    def setZeroPowerBehavior(self, b):
        self._m.zero_power_brake = (b == DcMotor.ZeroPowerBehavior.BRAKE)

    def setTargetPosition(self, t):
        self._m.target = int(t)

    def getTargetPosition(self):
        return self._m.target

    def setTargetPositionTolerance(self, t):
        self._m.target_tolerance = int(t)

    def getCurrentPosition(self):
        self._check()
        return self._m.position()

    def isBusy(self):
        self._check()
        return self._m.busy()

    # DcMotorEx extras
    def getVelocity(self, unit=None):
        v = self._m.raw_tps * self._m.direction
        if unit == AngleUnit.DEGREES:
            return v / self._m.ticks_per_rev * 360
        if unit == AngleUnit.RADIANS:
            return v / self._m.ticks_per_rev * 2 * math.pi
        return v

    def setVelocity(self, v, unit=None):
        self._check()
        if unit == AngleUnit.DEGREES:
            v = v / 360 * self._m.ticks_per_rev
        elif unit == AngleUnit.RADIANS:
            v = v / (2 * math.pi) * self._m.ticks_per_rev
        if self._ctx.writes_enabled():
            if self._m.mode == DcMotor.RunMode.RUN_TO_POSITION:
                self._m.power = Range.clip(abs(v) / self._m.max_tps, 0, 1)
            else:
                self._m.target_velocity = float(v)
                if self._m.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER:
                    self._m.mode = DcMotor.RunMode.RUN_USING_ENCODER

    def getCurrent(self, unit=None):
        return abs(self._m.applied) * 4.0

    def getMotorType(self):
        return self

    def getTicksPerRev(self):
        return self._m.ticks_per_rev


DcMotorEx = DcMotor


class Servo(HardwareDevice):
    class Direction:
        FORWARD, REVERSE = "FORWARD", "REVERSE"

    @property
    def _s(self):
        return self._robot.servos[self._name]

    def setPosition(self, p):
        self._check()
        s = self._s
        p = Range.clip(p, 0.0, 1.0)
        if s.direction < 0:
            p = 1.0 - p
        lo, hi = s.scale
        s.commanded = lo + p * (hi - lo)
        s.position = p

    def getPosition(self):
        return self._s.position

    def setDirection(self, d):
        self._s.direction = -1 if d == Servo.Direction.REVERSE else 1

    def scaleRange(self, lo, hi):
        self._s.scale = (lo, hi)


class CRServo(HardwareDevice):
    Direction = DcMotorSimple.Direction

    @property
    def _s(self):
        return self._robot.servos[self._name]

    def setPower(self, p):
        self._check()
        self._s.power = Range.clip(p, -1, 1) * self._s.direction

    def getPower(self):
        return self._s.power

    def setDirection(self, d):
        self._s.direction = -1 if d == DcMotorSimple.Direction.REVERSE else 1


class DistanceSensor(HardwareDevice):
    OUT_OF_RANGE_MM = 8190.0

    def getDistance(self, unit=DistanceUnit.CM):
        self._check()
        c = self._robot.comp(self._name)
        p, d = self._robot.comp_world(c)
        dist = self._world.raycast(p, d, float(c.get("max_range", 78.0)), ignore_robot=self._robot)
        if dist is None:
            return DistanceUnit.from_inch(self.OUT_OF_RANGE_MM / 25.4, unit)
        return DistanceUnit.from_inch(dist, unit)


class TouchSensor(HardwareDevice):
    def isPressed(self):
        self._check()
        c = self._robot.comp(self._name)
        p, d = self._robot.comp_world(c)
        dist = self._world.raycast(p, d, 0.8, ignore_robot=self._robot)
        return dist is not None

    def getValue(self):
        return 1.0 if self.isPressed() else 0.0


class NormalizedRGBA:
    def __init__(self, r, g, b, a):
        self.red, self.green, self.blue, self.alpha = r, g, b, a

    def toColor(self):
        return (int(self.alpha * 255) << 24) | (int(self.red * 255) << 16) | (int(self.green * 255) << 8) | int(self.blue * 255)


class ColorSensor(HardwareDevice):
    """REV Color Sensor V3 style: colors + proximity. Sees balls up to ~2 in away and floor tape."""
    gain = 1.0

    def _sample(self):
        self._check()
        c = self._robot.comp(self._name)
        p, d = self._robot.comp_world(c)
        w = self._world
        look = (p[0] + d[0] * 1.0, p[1] + d[1] * 1.0, p[2] + d[2] * 1.0)
        b, bd = w.ball_near(look, 1.6)
        if b is not None:
            rgb = w.ball_color(b)
            dist = max(0.0, bd)
        else:
            hit = w.raycast(p, d, 6.0, ignore_robot=self._robot, include_balls=False)
            dist = hit if hit is not None else 6.0
            if d[2] < -0.5 and p[2] < 4.0:
                fx, fy = p[0] + d[0] * dist, p[1] + d[1] * dist
                rgb = w.floor_color(fx, fy)
            elif hit is not None:
                rgb = (0.5, 0.5, 0.5)
            else:
                rgb = (0.02, 0.02, 0.02)
        light = max(0.05, 1.0 - dist / 6.0)
        return [v * light for v in rgb], dist

    def red(self):
        return int(self._sample()[0][0] * 1000 * self.gain)

    def green(self):
        return int(self._sample()[0][1] * 1000 * self.gain)

    def blue(self):
        return int(self._sample()[0][2] * 1000 * self.gain)

    def alpha(self):
        rgb = self._sample()[0]
        return int(sum(rgb) / 3 * 1000 * self.gain)

    def argb(self):
        return self.getNormalizedColors().toColor()

    def getNormalizedColors(self):
        rgb, _ = self._sample()
        g = self.gain
        return NormalizedRGBA(min(1, rgb[0] * g), min(1, rgb[1] * g), min(1, rgb[2] * g), min(1, sum(rgb) / 3 * g))

    def setGain(self, g):
        self.gain = g

    def getGain(self):
        return self.gain

    def getDistance(self, unit=DistanceUnit.CM):
        return DistanceUnit.from_inch(self._sample()[1], unit)

    def enableLed(self, on):
        pass


NormalizedColorSensor = ColorSensor
RevColorSensorV3 = ColorSensor


class YawPitchRollAngles:
    def __init__(self, yaw, pitch=0.0, roll=0.0):
        self._y, self._p, self._r = yaw, pitch, roll

    def getYaw(self, unit=AngleUnit.DEGREES):
        return AngleUnit.from_rad(self._y, unit)

    def getPitch(self, unit=AngleUnit.DEGREES):
        return AngleUnit.from_rad(self._p, unit)

    def getRoll(self, unit=AngleUnit.DEGREES):
        return AngleUnit.from_rad(self._r, unit)


class AngularVelocity:
    def __init__(self, z, unit):
        self.xRotationRate = 0.0
        self.yRotationRate = 0.0
        self.zRotationRate = AngleUnit.from_rad(z, unit)


class IMU(HardwareDevice):
    class Parameters:
        def __init__(self, *a, **k):
            pass

    def initialize(self, params=None):
        return True

    def resetYaw(self):
        self._robot.imu_offset = self._robot.th

    def getRobotYawPitchRollAngles(self):
        self._check()
        r = self._robot
        return YawPitchRollAngles((r.th - r.imu_offset + math.pi) % (2 * math.pi) - math.pi)

    def getRobotAngularVelocity(self, unit=AngleUnit.DEGREES):
        return AngularVelocity(self._robot.w, unit)


class RevHubOrientationOnRobot:
    class LogoFacingDirection:
        UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD = "UP", "DOWN", "LEFT", "RIGHT", "FORWARD", "BACKWARD"

    class UsbFacingDirection(LogoFacingDirection):
        pass

    def __init__(self, *a):
        pass


class GoBildaPinpointDriver(HardwareDevice):
    """Odometry computer: field pose relative to where it was last reset (or setPosition)."""

    def update(self):
        self._check()

    def resetPosAndIMU(self):
        r = self._robot
        r.odo_origin = (r.x, r.y, r.th)

    def recalibrateIMU(self):
        pass

    def setOffsets(self, *a, **k):
        pass

    def setEncoderResolution(self, *a, **k):
        pass

    def setEncoderDirections(self, *a, **k):
        pass

    def setPosition(self, pose):
        """Tell the pinpoint the robot is currently at `pose` (in its own frame)."""
        r = self._robot
        h = pose._h
        # choose an origin so the current robot pose maps to `pose`
        oth = r.th - h
        dx, dy = pose._x, pose._y
        c, s = math.cos(oth), math.sin(oth)
        r.odo_origin = (r.x - (dx * c - dy * s), r.y - (dx * s + dy * c), oth)

    def getPosition(self):
        self._check()
        x, y, h = self._robot.odo
        return Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h)

    def getPosX(self, unit=DistanceUnit.MM):
        return DistanceUnit.from_inch(self._robot.odo[0], unit)

    def getPosY(self, unit=DistanceUnit.MM):
        return DistanceUnit.from_inch(self._robot.odo[1], unit)

    def getHeading(self, unit=AngleUnit.RADIANS):
        return AngleUnit.from_rad(self._robot.odo[2], unit)

    def getVelX(self, unit=DistanceUnit.MM):
        r = self._robot
        return DistanceUnit.from_inch(r.vx, unit)

    def getVelY(self, unit=DistanceUnit.MM):
        return DistanceUnit.from_inch(self._robot.vy, unit)


class WebcamName(HardwareDevice):
    pass


# --------------------------------------------------------------------------- vision
class AprilTagPoseFtc:
    def __init__(self, x, y, z, yaw, pitch, roll, rng, bearing, elevation):
        self.x, self.y, self.z = x, y, z
        self.yaw, self.pitch, self.roll = yaw, pitch, roll
        self.range, self.bearing, self.elevation = rng, bearing, elevation


class AprilTagMetadata:
    def __init__(self, tid):
        self.id = tid
        self.name = f"BIOBUZZ Cell Tag {tid}"
        self.tagsize = 3.25


class AprilTagDetection:
    def __init__(self, tid, ftc_pose):
        self.id = tid
        self.metadata = AprilTagMetadata(tid)
        self.ftcPose = ftc_pose
        self.robotPose = None
        self.decisionMargin = 50.0
        self.hamming = 0


def camera_view(world, robot, c):
    """What a camera sees: its position, view basis and the AprilTags in view (facing it, inside the field
    of view and range, not blocked). Used by the vision API and by the sensor overlay."""
    p, d = robot.comp_world(c)
    fov = math.radians(float(c.get("fov", 70)))
    vfov = fov * 0.75
    rng_max = float(c.get("range", 144))
    yaw = robot.th + math.radians(c.get("yaw", 0))
    # camera basis: forward f, right rgt, up u
    f = d
    rgt = (math.sin(yaw), -math.cos(yaw), 0.0)
    u = (f[1] * rgt[2] - f[2] * rgt[1], f[2] * rgt[0] - f[0] * rgt[2], f[0] * rgt[1] - f[1] * rgt[0])
    u = tuple(-v for v in u) if u[2] < 0 else u
    tags = []
    for h in world.hives.values():
        for tid, tp, tn in h.tag_poses():
            v = (tp[0] - p[0], tp[1] - p[1], tp[2] - p[2])
            dist = math.sqrt(sum(a * a for a in v))
            if dist < 1e-6 or dist > rng_max:
                continue
            facing = -(v[0] * tn[0] + v[1] * tn[1] + v[2] * tn[2]) / dist
            if facing < 0.25:          # tag must face the camera
                continue
            cy = sum(a * b for a, b in zip(v, f))
            cx = sum(a * b for a, b in zip(v, rgt))
            cz = sum(a * b for a, b in zip(v, u))
            if cy <= 0:
                continue
            if abs(math.atan2(cx, cy)) > fov / 2 or abs(math.atan2(cz, cy)) > vfov / 2:
                continue
            # occlusion by robots / balls in between
            hit = world.raycast(p, (v[0] / dist, v[1] / dist, v[2] / dist), dist - 0.5, ignore_robot=robot)
            if hit is not None:
                continue
            tags.append({"id": tid, "pos": tp, "normal": tn, "dist": dist, "cx": cx, "cy": cy, "cz": cz,
                         "bearing": math.degrees(math.atan2(-cx, cy)), "elev": math.degrees(math.atan2(cz, cy)),
                         "tag_yaw": math.degrees(math.atan2(tn[0], tn[1]))})
    return {"pos": p, "f": f, "r": rgt, "u": u, "fov": fov, "vfov": vfov, "range": rng_max, "tags": tags}


class AprilTagProcessor:
    """Detections are computed from the camera component of the same VisionPortal."""

    def __init__(self):
        self._camera = None

    @staticmethod
    def easyCreateWithDefaults():
        return AprilTagProcessor()

    class Builder:
        def __init__(self):
            self._p = AprilTagProcessor()

        def __getattr__(self, name):
            # setDrawAxes(...), setOutputUnits(...), setLensIntrinsics(...) ... all accepted
            return lambda *a, **k: self

        def build(self):
            return self._p

    def setDecimation(self, d):
        pass

    def getDetections(self):
        cam = self._camera
        if cam is None:
            return []
        cam._check()
        robot, world = cam._robot, cam._world
        c = robot.comp(cam._name)
        if c is None:
            return []
        return [AprilTagDetection(v["id"], AprilTagPoseFtc(v["cx"], v["cy"], v["cz"], v["tag_yaw"], 0.0, 0.0,
                                                           v["dist"], v["bearing"], v["elev"]))
                for v in camera_view(world, robot, c)["tags"]]

    def getFreshDetections(self):
        return self.getDetections()


class VisionPortal:
    def __init__(self, camera, processors):
        self.camera = camera
        for pr in processors:
            pr._camera = camera

    @staticmethod
    def easyCreateWithDefaults(camera, *processors):
        return VisionPortal(camera, processors)

    class Builder:
        def __init__(self):
            self._cam = None
            self._procs = []

        def setCamera(self, cam):
            self._cam = cam
            return self

        def addProcessor(self, p):
            self._procs.append(p)
            return self

        def addProcessors(self, *ps):
            self._procs.extend(ps)
            return self

        def __getattr__(self, name):
            return lambda *a, **k: self

        def build(self):
            return VisionPortal(self._cam, self._procs)

    def close(self):
        pass

    def stopStreaming(self):
        pass

    def resumeStreaming(self):
        pass

    def setProcessorEnabled(self, p, on):
        pass


# --------------------------------------------------------------------------- hardware map
_TYPE_FOR_KIND = {
    "motor": (DcMotor,), "servo": (Servo,), "crservo": (CRServo,), "distance": (DistanceSensor,),
    "color": (ColorSensor, DistanceSensor), "camera": (WebcamName,), "touch": (TouchSensor,),
    "imu": (IMU,), "odometry": (GoBildaPinpointDriver,),
}


class _DeviceMapping:
    def __init__(self, hw, cls):
        self._hw, self._cls = hw, cls

    def get(self, name):
        return self._hw.get(self._cls, name)


class HardwareMap:
    def __init__(self, ctx):
        self._ctx = ctx
        self.dcMotor = _DeviceMapping(self, DcMotor)
        self.servo = _DeviceMapping(self, Servo)
        self.crservo = _DeviceMapping(self, CRServo)
        self.touchSensor = _DeviceMapping(self, TouchSensor)
        self.colorSensor = _DeviceMapping(self, ColorSensor)
        self.voltageSensor = []

    def names(self):
        """All configured device names with their kind."""
        r = self._ctx.robot
        out = {n: "motor" for n in r.motors}
        out.update({n: ("crservo" if s.continuous else "servo") for n, s in r.servos.items()})
        for c in r.components:
            if c["type"] in ("distance", "color", "camera", "touch", "imu", "odometry"):
                out[c["name"]] = c["type"]
        return out

    def get(self, cls, name=None):
        if name is None and isinstance(cls, str):   # hardwareMap.get("name")
            cls, name = None, cls
        names = self.names()
        if name not in names:
            raise KeyError(f"No device named '{name}' in the robot configuration. "
                           f"Configured devices: {', '.join(sorted(names))}")
        kind = names[name]
        allowed = _TYPE_FOR_KIND.get(kind, ())
        if cls is None:
            cls = allowed[0]
        if cls is CRServo and kind == "servo":
            self._ctx.robot.servos[name].continuous = True
        elif cls not in allowed and not (cls in (Servo, CRServo) and kind in ("servo", "crservo")):
            raise TypeError(f"Device '{name}' is a {kind}, it can't be used as {cls.__name__}")
        return cls(self._ctx, name)

    def tryGet(self, cls, name):
        try:
            return self.get(cls, name)
        except (KeyError, TypeError):
            return None


# --------------------------------------------------------------------------- gamepad & telemetry
class Gamepad:
    FIELDS = ["left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y", "left_trigger", "right_trigger"]
    BUTTONS = ["a", "b", "x", "y", "left_bumper", "right_bumper", "dpad_up", "dpad_down", "dpad_left",
               "dpad_right", "start", "back", "guide", "left_stick_button", "right_stick_button"]

    def __init__(self):
        for f in self.FIELDS:
            setattr(self, f, 0.0)
        for b in self.BUTTONS:
            setattr(self, b, False)
        self._prev = {b: False for b in self.BUTTONS}
        self._pressed = {b: False for b in self.BUTTONS}
        self._released = {b: False for b in self.BUTTONS}
        # PlayStation names
        self.cross = self.circle = self.square = self.triangle = False

    def _set(self, axes, buttons):
        for k, v in axes.items():
            setattr(self, k, float(v))
        for b in self.BUTTONS:
            now = bool(buttons.get(b, False))
            if now and not self._prev[b]:
                self._pressed[b] = True
            if not now and self._prev[b]:
                self._released[b] = True
            self._prev[b] = now
            setattr(self, b, now)
        self.cross, self.circle, self.square, self.triangle = self.a, self.b, self.x, self.y

    def _consume(self, store, b):
        v = store.get(b, False)
        store[b] = False
        return v

    # SDK 9+ edge detection helpers: aWasPressed(), dpadUpWasPressed() ...
    def __getattr__(self, name):
        for suffix, store in (("WasPressed", "_pressed"), ("WasReleased", "_released")):
            if name.endswith(suffix):
                base = name[: -len(suffix)]
                snake = "".join("_" + ch.lower() if ch.isupper() else ch for ch in base)
                return lambda: self._consume(self.__dict__[store], snake)
        raise AttributeError(name)

    def rumble(self, *a):
        pass


class Telemetry:
    def __init__(self):
        self._pending = []
        self.lines = []
        self.auto_clear = True

    def addData(self, caption, value="", *args):
        if args:
            try:
                value = value % args if "%" in str(value) else str(value).format(*args)
            except Exception:
                value = f"{value} {args}"
        if isinstance(value, float):
            value = f"{value:.3f}"
        self._pending.append(f"{caption}: {value}")
        return self

    def addLine(self, text=""):
        self._pending.append(str(text))
        return self

    def update(self):
        self.lines = list(self._pending)
        if self.auto_clear:
            self._pending = []
        return True

    def clear(self):
        self._pending = []

    def clearAll(self):
        self._pending = []
        self.lines = []

    def setAutoClear(self, v):
        self.auto_clear = v

    def speak(self, *a):
        pass
