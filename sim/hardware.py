"""FTC SDK look-alike classes. Robot code imports these through `from ftc import *`.

Names follow the Java SDK (camelCase) so code can be ported back and forth easily.
"""
import math
import time as _time

from . import geometry as G
from .robot import PWM_DEFAULT_US
from .tag_detect import tag_angles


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
        a = self._m.current                     # amps from the motor model
        return a * 1000.0 if str(unit or "").upper().endswith("MILLIAMPS") else a

    def setVelocityPIDFCoefficients(self, p, i, d, f):
        """The hub's velocity loop gains (hub units, like the SDK: F ~ 32767 / max ticks per second)."""
        self._m.pidf = (float(p), float(i), float(d), float(f))
        self._m._integral = 0.0

    def setPIDFCoefficients(self, mode, c):
        if str(mode).endswith("RUN_TO_POSITION"):
            self.setPositionPIDFCoefficients(getattr(c, "p", 5.0))
        else:
            self.setVelocityPIDFCoefficients(c.p, c.i, c.d, c.f)

    def setPositionPIDFCoefficients(self, p):
        self._m.pos_p = float(p)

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
        c = lo + p * (hi - lo)
        (a, b), (da, db) = s.pwm, PWM_DEFAULT_US
        if (a, b) != (da, db):       # pulse width in the set range, as a position in the default range
            c = Range.clip((a + c * (b - a) - da) / (db - da), 0.0, 1.0)
        s.commanded = c
        s.position = p

    def getPosition(self):
        return self._s.position

    def setDirection(self, d):
        self._s.direction = -1 if d == Servo.Direction.REVERSE else 1

    def scaleRange(self, lo, hi):
        self._s.scale = (lo, hi)

    def setPwmRange(self, lower_us, upper_us):
        self._s.pwm = (float(lower_us), float(upper_us))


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


def _rng(robot, key):
    """A random number stream per robot and sensor (noise, drift): same run, same numbers."""
    rngs = robot.__dict__.setdefault("sensor_rng", {})
    if key not in rngs:
        import random
        rngs[key] = random.Random(f"{getattr(robot, 'alliance', '')}:{key}")
    return rngs[key]


# REV 2m Distance Sensor (VL53L0X time-of-flight). It sends an infrared pulse into a cone and times the echo;
# it does NOT know where things are. Modeled from the light that comes back:
#   * the beam is a cone (~25 deg wide): rays across it hit different things (the floor too, if mounted low);
#   * echoes from things at about the same distance add up; the strongest group of echoes wins;
#   * an echo's strength = beam strength x surface reflectance x cos(angle it hits) / distance^2: dark or
#     slanted surfaces, and small things at the edge of the cone, are read late or not at all;
#   * max_range (robot config) is the range for a white wall straight ahead; anything weaker gives up sooner;
#   * noise ~1 % + 0.1 in, more near the range limit; a new reading every 33 ms (the sensor's timing budget).
# The numbers are estimates from the datasheet, not measured on a REV sensor.
TOF_PERIOD_S = 0.033
TOF_WHITE = 0.9                   # reflectance max_range is given for
TOF_RAYS = [(0.0, 0.0, 1.0)] + [(a, k * 60.0 + o, w) for a, n, o, w in ((5.0, 6, 0.0, 0.61), (10.0, 6, 30.0, 0.14))
                                for k in range(n)]          # (off-axis deg, around deg, beam strength)


def tof_measure(world, robot, c):
    """One reading of a time-of-flight distance sensor: inches, or None (no echo strong enough)."""
    p, f = robot.comp_world(c)
    up = (0.0, 0.0, 1.0) if abs(f[2]) < 0.95 else (1.0, 0.0, 0.0)
    s1 = (f[1] * up[2] - f[2] * up[1], f[2] * up[0] - f[0] * up[2], f[0] * up[1] - f[1] * up[0])
    n = math.sqrt(sum(v * v for v in s1)) or 1.0
    s1 = tuple(v / n for v in s1)
    s2 = (f[1] * s1[2] - f[2] * s1[1], f[2] * s1[0] - f[0] * s1[2], f[0] * s1[1] - f[1] * s1[0])
    max_range = float(c.get("max_range", 78.0))
    echoes, total_w = [], 0.0
    for off, around, w in TOF_RAYS:
        a, b = math.radians(off), math.radians(around)
        ca, sa = math.cos(a), math.sin(a)
        d = tuple(f[i] * ca + sa * (math.cos(b) * s1[i] + math.sin(b) * s2[i]) for i in range(3))
        total_w += w
        hit = world.ray_hit(p, d, max_range * 1.6, ignore_robot=robot)
        if hit is None:
            continue
        t, nrm, refl, _ = hit
        cos_i = -sum(d[i] * nrm[i] for i in range(3))
        if cos_i > 0.02 and t > 0.05:
            echoes.append((t, w * refl * cos_i / (t * t)))
    if not echoes:
        return None
    echoes.sort()
    groups, cur = [], [echoes[0]]
    for e in echoes[1:]:
        (cur.append(e) if e[0] <= cur[-1][0] * 1.1 + 0.5 else (groups.append(cur), cur := [e]))
    groups.append(cur)
    best = max(groups, key=lambda g: sum(s for _, s in g))
    sig = sum(s for _, s in best)
    need = total_w * TOF_WHITE / (max_range * max_range)    # a white wall at max_range, filling the cone
    if sig < need:
        return None
    dist = sum(t * s for t, s in best) / sig
    sigma = (0.01 * dist + 0.1) * (1.0 + 2.0 * need / sig)
    return max(0.4, dist + _rng(robot, c["name"]).gauss(0.0, sigma))


class DistanceSensor(HardwareDevice):
    OUT_OF_RANGE_MM = 8190.0

    def getDistance(self, unit=DistanceUnit.CM):
        self._check()
        r, c = self._robot, self._robot.comp(self._name)
        st = r.__dict__.setdefault("tof_state", {}).setdefault(self._name, {"t": -1.0, "v": None})
        if self._world.time - st["t"] >= TOF_PERIOD_S or st["t"] > self._world.time:
            st["t"], st["v"] = self._world.time, tof_measure(self._world, r, c)
        if st["v"] is None:
            return DistanceUnit.from_inch(self.OUT_OF_RANGE_MM / 25.4, unit)
        return DistanceUnit.from_inch(st["v"], unit)


class VoltageSensor:
    """The hub's battery voltage: it sags while the motors pull current."""

    def __init__(self, ctx):
        self._ctx = ctx

    def getVoltage(self):
        return float(getattr(self._ctx.robot, "v_batt", 12.8))

    def getDeviceName(self):
        return "Control Hub"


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
        self._robot.imu_offset = self._robot.imu_yaw

    def getRobotYawPitchRollAngles(self):
        self._check()
        r = self._robot
        return YawPitchRollAngles((r.imu_yaw - r.imu_offset + math.pi) % (2 * math.pi) - math.pi)

    def getRobotAngularVelocity(self, unit=AngleUnit.DEGREES):
        return AngularVelocity(self._robot.imu_rate, unit)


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
        r.odo_origin = r.pinpoint_frame()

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
        # choose an origin so the pinpoint's current estimate maps to `pose`
        px, py, pth = r.pinpoint_frame()
        oth = pth - h
        dx, dy = pose._x, pose._y
        c, s = math.cos(oth), math.sin(oth)
        r.odo_origin = (px - (dx * c - dy * s), py - (dx * s + dy * c), oth)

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
        return DistanceUnit.from_inch(self._robot.odo_vel[0], unit)

    def getVelY(self, unit=DistanceUnit.MM):
        return DistanceUnit.from_inch(self._robot.odo_vel[1], unit)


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


class Point:
    """A picture position in pixels (OpenCV's Point: .x right, .y down)."""

    def __init__(self, x, y):
        self.x, self.y = float(x), float(y)


class AprilTagDetection:
    def __init__(self, tid, ftc_pose):
        self.id = tid
        self.metadata = AprilTagMetadata(tid)
        self.ftcPose = ftc_pose
        self.robotPose = None
        self.decisionMargin = 50.0
        self.hamming = 0
        self.center = None              # where the tag's middle is in the picture (pixels, 640x480), like the SDK


CAM_W, CAM_H = 640, 480          # VisionPortal's usual stream size: sets how many pixels a blur covers


# What the FTC SDK uses when it has NO calibration for the camera (no built-in one, no teamwebcamcalibrations.xml,
# no setLensIntrinsics): the docs only say pose "will be inaccurate". The sim assumes a centered lens and this fx
# (a built-in Logitech value); change SDK_GUESS_FX if your Driver Station disagrees.
SDK_GUESS_FX = 578.272


def lens(c):
    """The camera's real lens at 640x480: (fx, cx, cy) in pixels."""
    fx = (CAM_W / 2) / math.tan(math.radians(float(c.get("fov", 70))) / 2)
    return fx, CAM_W / 2 + float(c.get("cx_off", 0.0)), CAM_H / 2 + float(c.get("cy_off", 0.0))


def code_lens(robot, c):
    """The lens values the robot code's AprilTag processor computes the pose with: its setLensIntrinsics(...),
    else the calibration file if installed, else the SDK's guess."""
    k = getattr(robot, "cam_intrinsics", {}).get(c["name"])
    if k:
        return k
    if c.get("calibration", "installed") == "installed" or float(c.get("fps", 0) or 0) <= 0:
        return lens(c)
    return SDK_GUESS_FX, CAM_W / 2, CAM_H / 2


def defocus_px(c, dist_in):
    """Blur (pixels across) of something dist_in away when the lens is focused by hand at focus_in."""
    s = float(c.get("focus_in", 0) or 0)
    if s <= 0 or dist_in <= 0:
        return 0.0
    a_in = float(c.get("aperture_mm", 1.4)) / 25.4
    return a_in * lens(c)[0] * abs(1.0 / dist_in - 1.0 / s)


def _ftc_camera_axes(yaw, pitch, roll):
    """Camera right / up / forward in the FTC robot frame (x right, y forward, z up) from setCameraPose's angles
    (deg). All zero = camera looking straight up; pitch -90 = level, looking forward (FTC SDK convention)."""
    def rz(v, a):
        c, s = math.cos(a), math.sin(a)
        return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])

    def rx(v, a):
        c, s = math.cos(a), math.sin(a)
        return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])

    def ry(v, a):
        c, s = math.cos(a), math.sin(a)
        return (c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2])
    y, p, r = (math.radians(a) for a in (yaw, pitch, roll))
    rot3 = lambda v: rz(rx(ry(v, r), p), y)
    return rot3((1.0, 0.0, 0.0)), rot3((0.0, -1.0, 0.0)), rot3((0.0, 0.0, 1.0))


def robot_pose_from_tag(world, robot, c, pose, t):
    """What the SDK's AprilTagDetection.robotPose says: (x, y, heading rad) in the field frame, or None.
    Worked out like the SDK does, NOT from where the robot really is: the tag as the code sees it (with its lens
    calibration errors), where the tag library says the tag is (the HIVE at match start: a tipped HIVE moves its
    tags, so the answer is off), and where the code says the camera is (setCameraPose)."""
    cp = getattr(robot, "cam_pose_code", {}).get(c["name"])
    lib = getattr(world, "tag_library", {}).get(t["id"])
    if lib is None:
        lib = next(((p, n) for tid, p, n in world.test_tags if tid == t["id"]), None)
    if cp is None or lib is None or pose is None:
        return None
    # how the tag's face is turned, as the camera sees it (the pose solver gets this from the tag's corners)
    th = pose[2]
    yaw = th + math.radians(c.get("yaw", 0))
    pitch = math.radians(c.get("pitch", 0))
    f = (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))
    rgt = (math.sin(yaw), -math.cos(yaw), 0.0)
    u = (f[1] * rgt[2] - f[2] * rgt[1], f[2] * rgt[0] - f[0] * rgt[2], f[0] * rgt[1] - f[1] * rgt[0])
    u = tuple(-v for v in u) if u[2] < 0 else u
    n = t["normal"]
    n_cam = (sum(a * b for a, b in zip(n, rgt)), sum(a * b for a, b in zip(n, f)), sum(a * b for a, b in zip(n, u)))
    # camera -> robot with the code's camera pose
    R, U, F = _ftc_camera_axes(cp[3], cp[4], cp[5])
    to_robot = lambda a: [a[0] * R[i] + a[2] * U[i] + a[1] * F[i] for i in range(3)]     # a = (right, fwd, up)
    P = to_robot((t["cx"], t["cy"], t["cz"]))
    P = [P[0] + cp[0], P[1] + cp[1], P[2] + cp[2]]
    N = to_robot(n_cam)
    Ps, Ns = (P[1], -P[0]), (N[1], -N[0])                      # FTC robot frame -> forward, left
    if math.hypot(*Ns) < 0.05:
        return None
    lp, ln = lib
    hdg = math.atan2(ln[1], ln[0]) - math.atan2(Ns[1], Ns[0])
    ch, sh = math.cos(hdg), math.sin(hdg)
    x = lp[0] - (Ps[0] * ch - Ps[1] * sh)
    y = lp[1] - (Ps[0] * sh + Ps[1] * ch)
    return x, y, (hdg + math.pi) % (2 * math.pi) - math.pi


def as_code_sees(t, true_k, code_k):
    """A tag's pose as the code computes it from the picture: the tag lands at a pixel through the real lens,
    and the code turns that pixel (and the tag's size in pixels) back into a pose with ITS lens values."""
    fx, cx, cy = true_k
    gx, gcx, gcy = code_k
    if abs(fx - gx) < 1e-6 and abs(cx - gcx) < 1e-6 and abs(cy - gcy) < 1e-6:
        return t
    X, Y, Z = t["cx"], t["cy"], t["cz"]          # right, forward, up from the camera
    u, v = cx + fx * X / Y, cy - fx * Z / Y
    a, b = (u - gcx) / gx, (gcy - v) / gx
    rng = t["dist"] * gx / fx                    # a tag's size in pixels says its distance
    Y2 = rng / math.sqrt(1 + a * a + b * b)
    t = dict(t)
    t.update(cx=a * Y2, cy=Y2, cz=b * Y2, dist=rng, bearing=math.degrees(math.atan2(-a * Y2, Y2)),
             elev=math.degrees(math.atan2(b * Y2, Y2)))
    return t


def camera_view(world, robot, c):
    """What a camera sees: its position, view basis and the AprilTags in view (facing it, inside the field
    of view and range, not blocked). Used by the vision API and by the sensor overlay."""
    p, d = robot.comp_world(c)
    fov = math.radians(float(c.get("fov", 70)))
    vfov = 2 * math.atan(math.tan(fov / 2) * CAM_H / CAM_W)      # 4:3 picture, square pixels
    lfx, lcx, lcy = lens(c)
    rng_max = float(c.get("range", 144))
    yaw = robot.th + math.radians(c.get("yaw", 0))
    # camera basis: forward f, right rgt, up u
    f = d
    rgt = (math.sin(yaw), -math.cos(yaw), 0.0)
    u = (f[1] * rgt[2] - f[2] * rgt[1], f[2] * rgt[0] - f[0] * rgt[2], f[0] * rgt[1] - f[1] * rgt[0])
    u = tuple(-v for v in u) if u[2] < 0 else u
    tags = []
    for tid, tp, tn in world.all_tags():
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
        u_px, v_px = lcx + lfx * cx / cy, lcy - lfx * cz / cy        # where it lands in the 640x480 picture
        if not (0 <= u_px <= CAM_W and 0 <= v_px <= CAM_H):
            continue
        # occlusion by robots / balls in between
        hit = world.raycast(p, (v[0] / dist, v[1] / dist, v[2] / dist), dist - 0.5, ignore_robot=robot)
        if hit is not None:
            continue
        # how the tag is turned, seen by the camera: its right, down and into-the-tag directions
        t_up, t_in = G.tag_up(tid, tn), tuple(-a for a in tn)
        t_rgt = (t_in[1] * t_up[2] - t_in[2] * t_up[1], t_in[2] * t_up[0] - t_in[0] * t_up[2],
                 t_in[0] * t_up[1] - t_in[1] * t_up[0])
        t_yaw, t_pitch, t_roll = tag_angles(*[
            (sum(a * b for a, b in zip(w, rgt)), -sum(a * b for a, b in zip(w, u)), sum(a * b for a, b in zip(w, f)))
            for w in (t_rgt, tuple(-a for a in t_up), t_in)])
        tags.append({"id": tid, "pos": tp, "normal": tn, "dist": dist, "cx": cx, "cy": cy, "cz": cz,
                     "bearing": math.degrees(math.atan2(-cx, cy)), "elev": math.degrees(math.atan2(cz, cy)),
                     "tag_yaw": t_yaw, "tag_pitch": t_pitch, "tag_roll": t_roll})
    return {"pos": p, "f": f, "r": rgt, "u": u, "fov": fov, "vfov": vfov, "range": rng_max, "tags": tags}


PICTURES_PER_S = 30.0           # most camera pictures drawn and searched for tags per simulated second
CAM_PROCESS_S = 0.02             # AprilTag processing time on the Control Hub, per frame
TAG_SIZE_IN = 3.25
# Set by the app: renders the picture the robot's camera takes and finds the tags IN THAT PICTURE
# (sim/tag_detect.py). Without it (tests, no OpenCV) tags are found geometrically by camera_view.
IMAGE_CAMERA = None


# The camera sensor. A picture's brightness = exposure x gain: LIGHT_MS of exposure at 1x gain gives a normal
# picture under the field lights. Auto exposure uses the config's exposure and raises the gain to make up for
# the rest. UVC gain 0-255 = 1x-GAIN_MAX_X analog gain. Both are estimates (not measured on the real camera).
LIGHT_MS = 20.0
GAIN_MAX_X = 8.0


def gain_x(g):
    return 1.0 + (GAIN_MAX_X - 1.0) * min(max(float(g), 0.0), 255.0) / 255.0


def camera_sensor(robot, c):
    """(brightness, gain multiplier, exposure ms, gain 0-255) of a camera right now. brightness 1 = normal;
    above 1 the whites clip, below 1 the picture is dark. The code's manual exposure / setGain win."""
    auto_ms = float(c.get("exposure_ms", 0) or 0) or LIGHT_MS
    auto_g = min(GAIN_MAX_X, max(1.0, LIGHT_MS / auto_ms))
    auto_gain = round((auto_g - 1.0) / (GAIN_MAX_X - 1.0) * 255)
    ms = getattr(robot, "cam_exposure", {}).get(c["name"])
    g = getattr(robot, "cam_gain", {}).get(c["name"])
    if ms is None:
        ms = auto_ms
        g = auto_gain if g is None else g          # auto exposure: setGain still counts on most UVC cameras
    elif g is None:
        g = auto_gain                              # manual exposure keeps the gain auto exposure left
    gx = gain_x(g)
    return float(ms) * gx / LIGHT_MS, gx, float(ms), int(g)


TAG_WHITE, TAG_BLACK = 200.0, 12.0      # a tag's white and black in a normal picture (0-255)


def tag_contrast_ok(brightness, gx):
    """Can the decoder still tell the tag's black from its white? (Measured on pictures with sim/tag_detect.py:
    too dark fails first; the noise from gain alone doesn't stop it while the picture is bright enough.)"""
    w, b = min(255.0, TAG_WHITE * brightness), min(255.0, TAG_BLACK * brightness)
    sigma = math.sqrt((0.8 * gx) ** 2 + gx * (w + b) / 2 / 4.0)
    return (w - b) >= 20.0 + 1.5 * sigma


def camera_motion(robot, c):
    """Exposure (s), rolling-shutter readout time (s) and pixels per degree for a camera right now."""
    fps = float(c.get("fps", 0) or 0)
    exp_ms = getattr(robot, "cam_exposure", {}).get(c["name"], c.get("exposure_ms", 0))   # code's manual exposure wins
    exp = max(0.0, float(exp_ms or 0)) / 1000.0
    readout = 0.9 / fps if c.get("shutter") == "rolling" and fps > 0 else 0.0
    px_deg = CAM_W / float(c.get("fov", 70))
    return exp, readout, px_deg


def _cam_capture(world, robot, c):
    """Take one picture now: the ideal view, then motion blur (exposure) and rolling-shutter skew."""
    v = camera_view(world, robot, c)
    exp, readout, px_deg = camera_motion(robot, c)
    vfov = math.degrees(v["vfov"])
    p = v["pos"]
    true_k, code_k = lens(c), code_lens(robot, c)
    bright, gx = camera_sensor(robot, c)[:2]
    visible = tag_contrast_ok(bright, gx)      # too dark (or too blown out) and no tag can be read
    tags, lost, worst = [], 0, 0.0
    for t in v["tags"]:
        rx, ry = t["pos"][0] - p[0], t["pos"][1] - p[1]
        d2 = max(rx * rx + ry * ry, 1.0)
        # how fast the tag slides across the picture (deg/s, left +): robot turning + driving past it
        rate = math.degrees((rx * -robot.vy - ry * -robot.vx) / d2 - robot.w)
        tag_px = math.degrees(TAG_SIZE_IN / t["dist"]) * px_deg
        blur = abs(rate) * exp * px_deg + defocus_px(c, t["dist"])    # motion smear + out of focus
        worst = max(worst, blur)
        if blur > 1.5 + 0.15 * tag_px or not visible:      # too blurry / too dark for the AprilTag decoder
            lost += 1
            continue
        t = dict(t)
        t["blur_px"] = blur
        if readout:
            row = min(max(0.5 - t["elev"] / vfov, 0.0), 1.0)     # 0 = top row (read first)
            t["bearing"] += rate * readout * (row - 0.5)        # rows read later saw the robot turned further
            shear = rate * px_deg * readout * tag_px / CAM_H     # tag's bottom shifted vs. its top (px)
            t["tag_yaw"] += math.degrees(math.atan2(shear, max(tag_px, 1.0)))
            rh = math.hypot(t["cx"], t["cy"])
            b = math.radians(t["bearing"])
            t["cx"], t["cy"] = -rh * math.sin(b), rh * math.cos(b)
        tags.append(as_code_sees(t, true_k, code_k))
    lag = exp / 2 + readout / 2 + CAM_PROCESS_S
    # no picture here (geometry mode): an estimate of what a vision processor would measure on it
    est_mean = max(0.0, min(255.0, 105.0 * bright))
    est_spread = 14.0 * min(1.0, bright) / (1.0 + defocus_px(c, 48.0) + worst * 0.3)
    return {"t": world.time, "ready": world.time + lag, "tags": tags, "lost": lost, "blur": worst,
            "pose": (robot.x, robot.y, robot.th), "stats": (est_mean, est_spread)}


def _cam_update(world, robot, c, st):
    now = world.time
    period = 1.0 / float(c["fps"])
    if now < st.get("last", -1.0):          # match restarted: forget old frames
        st.clear()
    st["last"] = now
    if now >= st.get("next", -1.0):
        src = IMAGE_CAMERA
        if src is not None and src.wants(robot, c):
            src.request(world, robot, c, st)        # the app renders it, finds the tags, then queues the frame
            # drawing pictures is slow, and a Control Hub can't search 100 frames/s for AprilTags at 640x480
            # either: at most PICTURES_PER_S pictures are drawn and searched
            period = max(period, 1.0 / PICTURES_PER_S)
        else:
            st.setdefault("queue", []).append(_cam_capture(world, robot, c))
        nxt = st.get("next", now) + period
        st["next"] = nxt if nxt > now else now + period
    q = st.get("queue", [])
    while q and q[0]["ready"] <= now:
        fr = q.pop(0)
        if fr["t"] >= st.get("out", {}).get("t", -1.0):
            st["out"] = fr


def camera_frame(world, robot, c):
    """What the robot code gets from this camera right now: the newest *processed* frame.
    Ideal cameras (fps 0) see the field as it is this instant."""
    if float(c.get("fps", 0) or 0) <= 0:
        v = camera_view(world, robot, c)
        return {"t": world.time, "tags": v["tags"], "lost": 0, "blur": 0.0, "pose": (robot.x, robot.y, robot.th)}
    frames = robot.__dict__.setdefault("cam_frames", {})
    st = frames.setdefault(c["name"], {})
    _cam_update(world, robot, c, st)
    return st.get("out") or {"t": world.time, "tags": [], "lost": 0, "blur": 0.0,
                             "pose": (robot.x, robot.y, robot.th), "first": True}


def camera_tick(world, robot):
    """Every sim step: cameras the code is using keep streaming at their own frame rate."""
    for name, st in list(robot.cam_frames.items()):
        c = robot.comp(name)
        if c is None or float(c.get("fps", 0) or 0) <= 0:
            continue
        _cam_update(world, robot, c, st)


class AprilTagProcessor:
    """Detections are computed from the camera component of the same VisionPortal."""

    def __init__(self):
        self._camera = None
        self.last_frame = None

    @staticmethod
    def easyCreateWithDefaults():
        return AprilTagProcessor()

    class Builder:
        def __init__(self):
            self._p = AprilTagProcessor()
            self._p._lens = None

        def setLensIntrinsics(self, fx, fy, cx, cy):
            self._p._lens = (float(fx), float(cx), float(cy))
            return self

        def __getattr__(self, name):
            # setDrawAxes(...), setOutputUnits(...), setLensIntrinsics(...) ... all accepted
            return lambda *a, **k: self

        def build(self):
            return self._p

    def setDecimation(self, d):
        cam = getattr(self, "_camera", None)
        r = getattr(getattr(self, "_ctx", None), "robot", None)
        if cam is not None and r is not None:
            r.__dict__.setdefault("cam_decimation", {})[getattr(cam, "_name", "")] = float(d)

    def getDetections(self):
        cam = self._camera
        if cam is None:
            return []
        cam._check()
        robot, world = cam._robot, cam._world
        c = robot.comp(cam._name)
        if c is None:
            return []
        fr = camera_frame(world, robot, c)
        self.last_frame = fr
        out = []
        for v in fr["tags"]:
            d = AprilTagDetection(v["id"], AprilTagPoseFtc(v["cx"], v["cy"], v["cz"], v["tag_yaw"],
                                                           v["tag_pitch"], v["tag_roll"],
                                                           v["dist"], v["bearing"], v["elev"]))
            d.decisionMargin = max(5.0, 50.0 - 6.0 * v.get("blur_px", 0.0))
            fx, lcx, lcy = lens(c)                       # the real lens: where the tag lands in the picture
            d.center = Point(lcx + fx * v["cx"] / v["cy"], lcy - fx * v["cz"] / v["cy"])
            d.robotPose = robot_pose_from_tag(world, robot, c, fr.get("pose"), v)     # (x, y, heading rad) or None
            out.append(d)
        return out

    def getFreshDetections(self):
        return self.getDetections()


class VisionPortal:
    def __init__(self, camera, processors):
        self.camera = camera
        for pr in processors:
            pr._camera = camera
            if getattr(pr, "_lens", None) and camera is not None:
                camera._robot.__dict__.setdefault("cam_intrinsics", {})[camera._name] = pr._lens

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

    def getCameraControl(self, kind=None):
        """ExposureControl: setMode("Manual") + setExposure(ms) makes the simulated camera blur less.
        FocusControl: the goBILDA lenses are focused by hand, so the code can't change the focus."""
        if kind is not None and "Focus" in getattr(kind, "__name__", str(kind)):
            return FocusControl()
        return ExposureControl(self.camera)

    def getFps(self):
        cam = self.camera
        c = cam._robot.comp(cam._name) if cam is not None else None
        fps = float(c.get("fps", 0) or 0) if c else 0.0
        return fps if fps > 0 else 30.0

    def close(self):
        pass


class FocusControl:
    """The lens is turned by hand (robot config: Focus (in)): the camera has no focus control."""
    def getMode(self):
        return "Fixed"

    def setMode(self, mode):
        return str(mode).endswith("Fixed")

    def isModeSupported(self, mode):
        return str(mode).endswith("Fixed")

    def isFocusLengthSupported(self):
        return False

    def setFocusLength(self, f):
        return False

    def getFocusLength(self):
        return 0.0

    def getMinFocusLength(self):
        return 0.0

    def getMaxFocusLength(self):
        return 0.0


class ExposureControl:
    class Mode:
        Auto, Manual = "Auto", "Manual"

    def __init__(self, camera):
        self._cam = camera
        self._mode = "Auto"
        self._ms = 15.0

    def _send(self):
        exp = self._cam._robot.__dict__.setdefault("cam_exposure", {})
        if self._mode == "Manual":
            exp[self._cam._name] = self._ms
        else:
            exp.pop(self._cam._name, None)

    def getMode(self):
        return self._mode

    def setMode(self, mode):
        self._mode = "Manual" if str(mode).endswith("Manual") else "Auto"
        self._send()
        return True

    def setExposure(self, duration, unit=None):
        ms = float(duration)
        u = str(unit or "MILLISECONDS").upper()
        ms = ms / 1000.0 if "MICRO" in u else ms / 1e6 if "NANO" in u else ms * 1000.0 if u.endswith("SECONDS") and "MILLI" not in u else ms
        self._ms = min(max(ms, 1.0), 204.0)
        self._send()
        return True

    def getExposure(self, unit=None):
        return self._ms

    # GainControl (getCameraControl returns this object for it too)
    def setGain(self, g):
        self._cam._robot.__dict__.setdefault("cam_gain", {})[self._cam._name] = int(min(max(g, 0), 255))
        return True

    def getGain(self):
        return getattr(self._cam._robot, "cam_gain", {}).get(self._cam._name, 0)

    def getMinGain(self):
        return 0

    def getMaxGain(self):
        return 255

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
        self.voltageSensor = [VoltageSensor(ctx)]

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
