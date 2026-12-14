"""Robot configuration (JSON) and the simulated robot: drive train, motors, servos, mechanisms.

Robot frame (used for every component position in the config):
  x = forward, y = left, z = up, inches, origin = center of the robot on the floor.
  yaw = degrees counter-clockwise from forward, pitch = degrees up (+) / down (-).
"""
import copy
import json
import math
import os

from . import geometry as G
from .physics import obb_corners, rot

COMPONENT_TYPES = ["distance", "color", "camera", "touch", "imu", "odometry",
                   "intake", "launcher", "motor", "servo", "crservo"]

COMPONENT_DEFAULTS = {
    "distance": {"pitch": 0.0, "max_range": 78.0},
    "color": {"pitch": -90.0},
    "camera": {"pitch": 20.0, "fov": 70.0, "range": 144.0, "model": "ideal", "fps": 0.0, "exposure_ms": 0.0,
               "shutter": "global", "focus_in": 0.0, "calibration": "installed"},
    "touch": {},
    "imu": {},
    "odometry": {},
    "intake": {"motor": "intake", "width": 12.0, "capacity": 5, "assist_reach": 3.0},
    "launcher": {"pitch": 45.0, "max_speed": 300.0, "motor": "flywheel", "feeder": "feeder",
                 "hood": "", "pitch_min": 25.0, "pitch_max": 70.0, "feed_interval": 0.25,
                 "shot_slowdown": 0.15},   # flywheel speed lost per ball launched (0.15 = 15 %)
    "motor": {"max_rpm": 312.0, "ticks_per_rev": 537.7},
    "servo": {},
    "crservo": {},
}

# Real cameras. "ideal" = the old behavior: every call sees the field right now, no blur.
# fps: new frames per second. exposure_ms: blur while moving. rolling shutter: rows are read one after
# another (top to bottom, ~0.9 of a frame), so a turning robot sees tags shifted and skewed.
CAMERA_MODELS = {
    "ideal": {"fps": 0.0, "exposure_ms": 0.0, "shutter": "global"},
    # Lenses from goBILDA's calibration file (3122-0004-0001_calibrations.zip, teamwebcamcalibrations.xml), 640x480:
    #   global shutter (OV9782, USB 0x0C45:0x0366): fx 545.584, principal point (350.588, 223.150) -> 60.8 deg wide
    #   (the 70 deg goBILDA lists is the full 1280x800 picture; 640x480 crops the sides).
    #   rolling shutter (USB 0x0BDA:0x5805, the SDK's built-in goBILDA calibration): fx 481.985, (334.203, 241.948).
    # cx_off / cy_off: where the lens center falls, in pixels from the picture center (right +, down +).
    # Both lenses are focused BY HAND (focus_in: the distance it is sharp at; 0 = always sharp).
    # aperture_mm: lens opening (focal length / f-number), sets how fast things blur away from focus_in.
    # exposure_ms: what auto exposure picks (it raises the gain for the rest, see sim/hardware.py camera_sensor)
    "goBILDA rolling 30fps": {"fov": 67.2, "cx_off": 14.2, "cy_off": 1.9, "fps": 30.0, "exposure_ms": 20.0,
                              "shutter": "rolling", "focus_in": 48.0, "aperture_mm": 1.4, "calibration": "installed"},
    "goBILDA global 100fps": {"fov": 60.8, "cx_off": 30.6, "cy_off": -16.85, "fps": 100.0, "exposure_ms": 10.0,
                              "shutter": "global", "focus_in": 48.0, "aperture_mm": 1.4, "calibration": "not installed"},
    "custom": {},
}

DEFAULT_CONFIG = {
    "name": "Default Bot",
    "alliance": "red",
    "size": {"length": 17.0, "width": 17.0, "height": 15.0},
    "drive": {
        "type": "mecanum",                 # mecanum | tank
        "max_speed": 60.0,                 # in/s at full power
        "max_turn_rate": 360.0,            # deg/s cap
        "accel_time": 0.15,                # seconds to reach commanded speed
        "track_width": 14.0,
        "wheel_base": 12.0,
        "wheel_diameter": 4.09,
        "ticks_per_rev": 537.7,
        # On a real robot the left motors are mirrored: power +1 spins the left wheels BACKWARD,
        # so your code must call setDirection(REVERSE) on them - exactly like the real thing.
        "left_side_mirrored": True,
        "motors": {"front_left": "frontLeft", "front_right": "frontRight",
                   "back_left": "backLeft", "back_right": "backRight"},
    },
    "model": {"file": "", "units": "auto", "scale": 1.0, "rotation": [0.0, 0.0, 0.0],
              "offset": [0.0, 0.0, 0.0], "show_hitbox": False},
    "start_pose": None,                    # {"x":..,"y":..,"heading":..} or null = alliance default
    # per-device settings from the editor's Motors / Servos tabs, by hardware name:
    #   motor: max_rpm, ticks_per_rev, reversed (mounted backwards), power (max output %), spin_up (s)
    #   servo: reversed, travel_time (s for the full 0..1 range), power (CR servo max output %)
    "motor_settings": {},
    "servo_settings": {},
    "components": [
        {"type": "imu", "name": "imu", "pos": [0, 0, 4], "yaw": 0},
        {"type": "odometry", "name": "pinpoint", "pos": [0, 0, 1], "yaw": 0},
        {"type": "distance", "name": "frontDistance", "pos": [8.5, 0, 3], "yaw": 0},
        {"type": "distance", "name": "leftDistance", "pos": [0, 8.5, 3], "yaw": 90},
        {"type": "color", "name": "floorColor", "pos": [-4, -6, 0.8], "yaw": 0, "pitch": -90},
        {"type": "camera", "name": "Webcam 1", "pos": [7, 0, 12], "yaw": 0, "pitch": 30,
         "fov": 70, "range": 144},
        {"type": "touch", "name": "backBumper", "pos": [-8.6, 0, 3], "yaw": 180},
        {"type": "intake", "name": "intake", "pos": [9, 0, 1.5], "yaw": 0, "width": 12,
         "capacity": 5, "motor": "intake"},
        {"type": "launcher", "name": "launcher", "pos": [-3, 0, 14], "yaw": 0, "pitch": 50,
         "max_speed": 300, "motor": "flywheel", "feeder": "feeder", "hood": "hood",
         "pitch_min": 25, "pitch_max": 70},
    ],
}


def _merge(base, extra):
    out = copy.deepcopy(base)
    for k, v in (extra or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def normalize_component(c):
    c = dict(c)
    c.setdefault("type", "distance")
    c.setdefault("name", c["type"])
    c.setdefault("pos", [0.0, 0.0, 0.0])
    c["pos"] = [float(v) for v in c["pos"]]
    c.setdefault("yaw", 0.0)
    for k, v in COMPONENT_DEFAULTS.get(c["type"], {}).items():
        c.setdefault(k, v)
    return c


MECHANISM_TYPES = ("intake", "launcher")
_REF_KEYS = {"intake": ("motor",), "launcher": ("motor", "feeder", "hood")}
_DRIVE_LABELS = {"front_left": "drive motor, front left", "front_right": "drive motor, front right",
                 "back_left": "drive motor, back left", "back_right": "drive motor, back right"}
_GENERIC = {"motor", "servo", "crservo"}


def hardware_names(cfg):
    """Every name the robot's code can ask hardwareMap for, in config order: [(name, [what it is, ...])]."""
    out = {}

    def add(name, what):
        if name:
            out.setdefault(name, [])
            if what not in out[name]:
                out[name].append(what)
    for key, lbl in _DRIVE_LABELS.items():
        add(cfg.get("drive", {}).get("motors", {}).get(key, ""), lbl)
    for c in cfg.get("components", []):
        t = c.get("type")
        if t not in MECHANISM_TYPES:
            add(c.get("name", ""), t)
    for c in cfg.get("components", []):
        t = c.get("type")
        if t == "intake":
            add(c.get("motor", ""), "intake motor")
            for sv in c.get("assist_servos", []) or []:
                add(sv, "intake side-wheel servo")
        elif t == "launcher":
            add(c.get("motor", ""), "launcher flywheel motor")
            add(c.get("feeder", ""), "launcher feeder servo")
            add(c.get("hood", ""), "launcher hood servo")
    # "motor" + "intake motor" says the same thing twice: keep the more useful one
    return [(n, [w for w in ws if not (w in _GENERIC and len(ws) > 1)]) for n, ws in out.items()]


def rename_device(cfg, old, new):
    """Rename a hardware device everywhere in the config (drive motors, components and the mechanisms that
    use it). Returns how many places changed. Raises ValueError if the new name is empty or already taken."""
    new = (new or "").strip()
    if not new:
        raise ValueError("The name can't be empty.")
    if new == old:
        return 0
    if any(n == new for n, _ in hardware_names(cfg)):
        raise ValueError(f'"{new}" is already used by another device.')
    if any(c.get("name") == new for c in cfg.get("components", []) if c.get("type") in MECHANISM_TYPES):
        raise ValueError(f'"{new}" is already the name of a mechanism.')
    n = 0
    motors = cfg.get("drive", {}).get("motors", {})
    for k, v in motors.items():
        if v == old:
            motors[k] = new
            n += 1
    for c in cfg.get("components", []):
        if c.get("name") == old and c.get("type") not in MECHANISM_TYPES:
            c["name"] = new
            n += 1
        for key in _REF_KEYS.get(c.get("type"), ()):
            if c.get(key) == old:
                c[key] = new
                n += 1
        if c.get("assist_servos"):
            lst = [new if s == old else s for s in c["assist_servos"]]
            n += sum(1 for a, b in zip(c["assist_servos"], lst) if a != b)
            c["assist_servos"] = lst
    for key in ("motor_settings", "servo_settings"):
        d = cfg.get(key)
        if d and old in d:
            d[new] = d.pop(old)
            n += 1
    return n


DEVICE_TYPES = ["motor", "servo", "crservo", "distance", "color", "touch", "imu", "camera", "odometry"]
DEVICE_LABELS = {"motor": "Motor", "servo": "Servo", "crservo": "CR servo", "distance": "Distance",
                 "color": "Color", "touch": "Touch", "imu": "IMU", "camera": "Webcam", "odometry": "Pinpoint"}

# class names (Java and Python) in hardwareMap.get(X.class, "name") -> device type
_CLASS_TYPES = {
    "DcMotor": "motor", "DcMotorEx": "motor", "DcMotorSimple": "motor", "DcMotorImplEx": "motor",
    "Servo": "servo", "ServoImplEx": "servo", "CRServo": "crservo", "CRServoImplEx": "crservo",
    "DistanceSensor": "distance", "Rev2mDistanceSensor": "distance",
    "ColorSensor": "color", "NormalizedColorSensor": "color", "RevColorSensorV3": "color",
    "TouchSensor": "touch", "RevTouchSensor": "touch", "DigitalChannel": "touch",
    "IMU": "imu", "WebcamName": "camera", "GoBildaPinpointDriver": "odometry",
}
# hardwareMap.dcMotor.get("name") style
_MAPPING_TYPES = {"dcMotor": "motor", "servo": "servo", "crservo": "crservo", "touchSensor": "touch",
                  "digitalChannel": "touch", "colorSensor": "color", "imu": "imu"}


def name_taken(cfg, name):
    return (any(n == name for n, _ in hardware_names(cfg))
            or any(c.get("name") == name for c in cfg.get("components", [])))


def default_device_pos(cfg, t):
    """Where a new device sits on the robot until it is placed: center for IMU/Pinpoint, front otherwise."""
    size = cfg.get("size", {})
    hl, h = size.get("length", 18.0) / 2, size.get("height", 12.0)
    if t in ("imu", "odometry", "motor", "servo", "crservo"):
        return [0.0, 0.0, 2.0 if t != "servo" else round(h / 2, 2)]
    if t == "camera":
        return [round(hl - 1, 2), 0.0, round(min(h, 10.0), 2)]
    if t == "color":
        return [round(hl - 1, 2), 0.0, 1.0]
    return [round(hl, 2), 0.0, 3.0]


def add_device(cfg, t, name, pos=None):
    """Add a hardware device (like adding it in the Driver Station config). Returns the new component.
    Raises ValueError for an unknown type, an empty name or a name that is already used."""
    name = (name or "").strip()
    if t not in DEVICE_TYPES:
        raise ValueError(f"Unknown device type '{t}'.")
    if not name:
        raise ValueError("The name can't be empty.")
    if name_taken(cfg, name):
        raise ValueError(f'"{name}" is already used by another device.')
    c = normalize_component({"type": t, "name": name, "pos": list(pos or default_device_pos(cfg, t)), "yaw": 0.0})
    cfg.setdefault("components", []).append(c)
    return c


def devices_in_code(folder):
    """Devices the OpModes ask hardwareMap for: {name: (type, [files])}. Reads .java and .py files."""
    import re
    get_re = re.compile(r'hardwareMap\s*\.\s*get\s*\(\s*([A-Za-z_][\w.]*?)(?:\.class)?\s*,\s*"([^"]+)"\s*\)')
    map_re = re.compile(r'hardwareMap\s*\.\s*(\w+)\s*\.\s*get\s*\(\s*"([^"]+)"\s*\)')
    found = {}
    for root, dirs, files in os.walk(folder):
        dirs[:] = [d for d in dirs if not d.startswith(".") and d != "__pycache__"]
        for f in files:
            if not f.endswith((".java", ".py")):
                continue
            p = os.path.join(root, f)
            try:
                with open(p, encoding="utf-8") as fh:
                    txt = fh.read()
            except (OSError, UnicodeDecodeError):
                continue
            hits = [(_CLASS_TYPES.get(cls.split(".")[-1]), n) for cls, n in get_re.findall(txt)]
            hits += [(_MAPPING_TYPES.get(m), n) for m, n in map_re.findall(txt)]
            for t, n in hits:
                if t is None:
                    continue
                prev = found.get(n)
                if prev is None:
                    found[n] = (t, [p])
                elif p not in prev[1]:
                    prev[1].append(p)
    return found


def missing_devices(cfg, folder):
    """Devices the code uses that the robot config doesn't have: [(name, type, [files])]."""
    have = {n for n, _ in hardware_names(cfg)}
    return [(n, t, fs) for n, (t, fs) in devices_in_code(folder).items() if n not in have]


def code_files_using(folder, name):
    """OpMode source files (.java / .py) under folder that mention the device name in quotes."""
    hits = []
    needle = '"' + name + '"'
    for root, dirs, files in os.walk(folder):
        dirs[:] = [d for d in dirs if not d.startswith(".") and d != "__pycache__"]
        for f in files:
            if f.endswith((".java", ".py")):
                p = os.path.join(root, f)
                try:
                    with open(p, encoding="utf-8") as fh:
                        txt = fh.read()
                except (OSError, UnicodeDecodeError):
                    continue
                if needle in txt or ("'" + name + "'") in txt:
                    hits.append(p)
    return hits


def rename_in_code(paths, old, new):
    """Replace "old" with "new" (and 'old' with 'new') in the given files. Returns how many were changed."""
    changed = 0
    for p in paths:
        with open(p, encoding="utf-8", newline="") as fh:
            txt = fh.read()
        out = txt.replace('"' + old + '"', '"' + new + '"').replace("'" + old + "'", "'" + new + "'")
        if out != txt:
            with open(p, "w", encoding="utf-8", newline="") as fh:
                fh.write(out)
            changed += 1
    return changed


def load_config(path=None):
    data = {}
    if path and os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    cfg = _merge(DEFAULT_CONFIG, data)
    if "components" in data:            # a list replaces, not merges
        cfg["components"] = data["components"]
    cfg["components"] = [normalize_component(c) for c in cfg["components"]]
    return cfg


def save_config(cfg, path):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)


# --------------------------------------------------------------------------- devices
class MotorState:
    def __init__(self, name, max_rpm=312.0, ticks_per_rev=537.7):
        self.name = name
        self.power = 0.0            # last setPower value
        self.direction = 1          # 1 FORWARD, -1 REVERSE
        self.mode = "RUN_WITHOUT_ENCODER"
        self.zero_power_brake = True
        self.target = 0
        self.target_tolerance = 10
        self.raw_ticks = 0.0        # physical encoder, motor sense
        self.offset = 0.0           # for STOP_AND_RESET
        self.raw_tps = 0.0          # physical ticks / second
        self.max_tps = max_rpm / 60.0 * ticks_per_rev
        self.ticks_per_rev = ticks_per_rev
        self.target_velocity = None  # setVelocity (ticks/s)
        self.applied = 0.0          # power actually applied after control mode (motor sense)
        self.is_drive = False
        self.mount = 1              # -1: mounted / wired backwards (shaft turns the other way for + power)
        self.power_limit = 1.0      # max output (1.0 = 100 %), e.g. a weak motor or a slipping belt
        self.spin_up = None         # seconds to reach speed (None = 0.25 s default)

    def output(self):
        """What the mechanism actually gets: applied power, mounting direction and power limit."""
        return self.applied * self.mount * self.power_limit

    def position(self):
        return int(round((self.raw_ticks - self.offset) * self.direction))

    def compute_applied(self):
        p = self.power
        if self.mode == "STOP_AND_RESET_ENCODER":
            self.offset = self.raw_ticks
            return 0.0
        if self.mode == "RUN_TO_POSITION":
            err = self.target - self.position()
            if abs(err) <= self.target_tolerance:
                cmd = 0.0
            else:
                cmd = max(-1.0, min(1.0, err * 0.01)) * abs(p)
            return cmd * self.direction
        if self.target_velocity is not None and self.mode == "RUN_USING_ENCODER":
            # the velocity PID reaches the target as long as the (limited) motor is fast enough
            cap = self.max_tps * max(0.05, self.power_limit)
            return max(-1.0, min(1.0, self.target_velocity / cap)) * self.direction
        return max(-1.0, min(1.0, p)) * self.direction

    def busy(self):
        return self.mode == "RUN_TO_POSITION" and abs(self.target - self.position()) > self.target_tolerance

    def update_free(self, dt):
        """Non-drive motor: simple first-order speed model."""
        self.applied = self.compute_applied()
        target = self.applied * self.power_limit * self.max_tps
        if self.applied == 0.0 and not self.zero_power_brake:
            k = 1.5 if self.spin_up is None else 0.4 / max(0.02, self.spin_up)
        else:
            k = 12.0 if self.spin_up is None else 3.0 / max(0.02, self.spin_up)
        self.raw_tps += (target - self.raw_tps) * min(1.0, k * dt)
        self.raw_ticks += self.raw_tps * dt


class ServoState:
    def __init__(self, name, continuous=False):
        self.name = name
        self.continuous = continuous
        self.position = 0.5 if not continuous else 0.0
        self.commanded = None
        self.power = 0.0
        self.direction = 1
        self.scale = (0.0, 1.0)
        self.actual = 0.5           # moves toward commanded at finite speed
        self.mount = 1              # -1: mounted backwards (horn turns the other way)
        self.travel_time = 0.286    # seconds for the full 0..1 range
        self.power_limit = 1.0      # CR servo max output

    @property
    def phys(self):
        """Where the horn really is (0..1), after mounting direction."""
        return self.actual if self.mount == 1 else 1.0 - self.actual

    @property
    def phys_power(self):
        """CR servo: what the wheel really gets."""
        return self.power * self.mount * self.power_limit

    def update(self, dt):
        if self.continuous:
            return
        if self.commanded is None:
            return
        tgt = self.commanded
        step = dt / max(0.02, self.travel_time)
        if abs(tgt - self.actual) <= step:
            self.actual = tgt
        else:
            self.actual += step if tgt > self.actual else -step


# --------------------------------------------------------------------------- robot
class Robot:
    def __init__(self, cfg, alliance=None, robot_id=0):
        self.id = robot_id
        self.cfg = cfg
        self.alliance = alliance or cfg.get("alliance", "red")
        self.dummy = False
        self.apply_config(cfg)
        self.reset_pose()

    # ---------------- config
    def apply_config(self, cfg):
        self.cfg = cfg
        size = cfg["size"]
        self.hl = float(size["length"]) / 2
        self.hw = float(size["width"]) / 2
        self.height = float(size["height"])
        d = cfg["drive"]
        self.drive_type = d.get("type", "mecanum")
        self.max_speed = float(d["max_speed"])
        self.accel_time = max(0.02, float(d.get("accel_time", 0.15)))
        self.max_turn = math.radians(float(d.get("max_turn_rate", 360)))
        self.track = float(d.get("track_width", 14.0))
        self.wheelbase = float(d.get("wheel_base", 12.0))
        self.wheel_circ = math.pi * float(d.get("wheel_diameter", 4.09))
        tpr = float(d.get("ticks_per_rev", 537.7))
        self.drive_tpr = tpr
        self.left_mirrored = bool(d.get("left_side_mirrored", True))
        # which side's motors are mounted mirrored ("left", "right" or "none"); overrides left_side_mirrored
        side = str(d.get("mirrored_side", "left" if self.left_mirrored else "none")).lower()
        self.mirrored_side = side if side in ("left", "right", "none") else "left"
        names = d["motors"]
        if self.drive_type == "tank":
            names = {k: names.get(k, "") for k in ("front_left", "front_right", "back_left", "back_right")}
        self.drive_names = names

        old_motors = getattr(self, "motors", {})
        old_servos = getattr(self, "servos", {})
        self.motors, self.servos = {}, {}
        wheel_rpm = self.max_speed / self.wheel_circ * 60.0
        for key, n in names.items():
            if n:
                m = old_motors.get(n) or MotorState(n, wheel_rpm, tpr)
                m.max_tps = wheel_rpm / 60.0 * tpr
                m.ticks_per_rev = tpr
                m.is_drive = True
                self.motors[n] = m
        self.components = cfg["components"]
        for c in self.components:
            t = c["type"]
            if t == "motor":
                self.motors[c["name"]] = old_motors.get(c["name"]) or MotorState(
                    c["name"], c.get("max_rpm", 312), c.get("ticks_per_rev", 537.7))
            elif t in ("servo", "crservo"):
                self.servos[c["name"]] = old_servos.get(c["name"]) or ServoState(c["name"], t == "crservo")
            elif t == "intake" and c.get("motor"):
                self.motors.setdefault(c["motor"], old_motors.get(c["motor"]) or MotorState(c["motor"], 1150, 145.1))
            elif t == "launcher":
                if c.get("motor"):
                    self.motors.setdefault(c["motor"], old_motors.get(c["motor"]) or MotorState(c["motor"], 6000, 28))
                for key in ("feeder", "hood"):
                    if c.get(key):
                        self.servos.setdefault(c[key], old_servos.get(c[key]) or ServoState(c[key]))
            if t == "intake":
                for sv in c.get("assist_servos", []) or []:
                    self.servos.setdefault(sv, old_servos.get(sv) or ServoState(sv, True))
        # component motors: the editor may change max_rpm / ticks_per_rev on a motor that already exists
        for c in self.components:
            if c["type"] == "motor" and c["name"] in self.motors:
                m = self.motors[c["name"]]
                m.ticks_per_rev = float(c.get("ticks_per_rev", 537.7))
                m.max_tps = float(c.get("max_rpm", 312)) / 60.0 * m.ticks_per_rev
        self._apply_device_settings(cfg)
        self.mech = {c["name"]: {"cooldown": 0.0, "last_feed": 0.0} for c in self.components
                     if c["type"] in ("intake", "launcher")}

    def _apply_device_settings(self, cfg):
        """Motors / Servos tab settings (cfg["motor_settings"], cfg["servo_settings"])."""
        ms_all = cfg.get("motor_settings") or {}
        for name, m in self.motors.items():
            ms = ms_all.get(name) or {}
            if not m.is_drive:
                if "ticks_per_rev" in ms:
                    m.ticks_per_rev = float(ms["ticks_per_rev"])
                if "max_rpm" in ms:
                    m.max_tps = float(ms["max_rpm"]) / 60.0 * m.ticks_per_rev
            m.mount = -1 if ms.get("reversed") else 1
            m.power_limit = max(0.0, min(1.0, float(ms.get("power", 100)) / 100.0))
            m.spin_up = float(ms["spin_up"]) if ms.get("spin_up") else None
        ss_all = cfg.get("servo_settings") or {}
        for name, sv in self.servos.items():
            ss = ss_all.get(name) or {}
            sv.mount = -1 if ss.get("reversed") else 1
            sv.travel_time = float(ss.get("travel_time", 0.286))
            sv.power_limit = max(0.0, min(1.0, float(ss.get("power", 100)) / 100.0))

    def comp(self, name):
        for c in self.components:
            if c["name"] == name:
                return c
        return None

    def start_pose(self):
        sp = self.cfg.get("start_pose")
        if sp:
            return float(sp["x"]), float(sp["y"]), float(sp["heading"])
        return G.DEFAULT_START[self.alliance]

    def reset_pose(self):
        x, y, hdg = self.start_pose()
        self.x, self.y, self.th = x, y, math.radians(hdg)
        self.vx = self.vy = self.w = 0.0          # field-frame velocity
        self.stored = []                          # ball indices held by the robot
        self.left_wall_ever = False
        self.power_up_sensors()
        for m in self.motors.values():
            m.power = 0.0
            m.raw_tps = 0.0
            m.target_velocity = None
        for s in self.servos.values():
            s.power = 0.0

    def reset_hardware(self):
        """New OpMode = fresh hardware state, like the real robot controller."""
        self.cam_frames = {}       # camera name -> frame state (see hardware.camera_frame)
        self.cam_exposure = {}     # camera name -> manual exposure (ms) the code set with ExposureControl
        for m in self.motors.values():
            m.power = 0.0
            m.direction = 1
            m.mode = "RUN_WITHOUT_ENCODER"
            m.zero_power_brake = True
            m.target_velocity = None
        for s in self.servos.values():
            s.power = 0.0
            s.direction = 1
            s.scale = (0.0, 1.0)

    def set_pose(self, x, y, th=None):
        """Pick the robot up and put it down here. The IMU feels the turn; the pinpoint's pods are off the
        ground, so it sees no movement (its gyro still feels the turn)."""
        dth = G.wrap_angle(th - self.th) if th is not None else 0.0
        self.x, self.y = x, y
        if th is not None:
            self.th = th
        self.vx = self.vy = self.w = 0.0
        self._free_pose = None
        if hasattr(self, "pp_track"):
            self.imu_yaw = G.wrap_angle(self.imu_yaw + dth)
            self.pp_pose[2] = G.wrap_angle(self.pp_pose[2] + dth)
            self.pp_track = [self.x, self.y, self.th]
            ox, oy, oth = self.odo_origin
            rx, ry = rot(self.pp_pose[0] - ox, self.pp_pose[1] - oy, -oth)
            self.odo = [rx, ry, G.wrap_angle(self.pp_pose[2] - oth)]

    def corners(self, x=None, y=None, th=None):
        return obb_corners(self.x if x is None else x, self.y if y is None else y,
                           self.th if th is None else th, self.hl, self.hw)

    def to_world(self, lx, ly, lz=0.0):
        dx, dy = rot(lx, ly, self.th)
        return self.x + dx, self.y + dy, lz

    def comp_world(self, c):
        """World position and direction vector of a component."""
        px, py, pz = c["pos"]
        wx, wy, wz = self.to_world(px, py, pz)
        yaw = self.th + math.radians(c.get("yaw", 0.0))
        pitch = math.radians(c.get("pitch", 0.0))
        d = (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))
        return (wx, wy, wz), d

    # ---------------- drive
    def _wheel_power(self, key):
        n = self.drive_names.get(key)
        m = self.motors.get(n) if n else None
        if not m:
            return 0.0
        m.applied = m.compute_applied()
        p = m.output()
        if self.mirrored_side != "none" and key.endswith(self.mirrored_side):
            p = -p            # motor turns its shaft forward, but the wheel goes backward
        return p

    def chassis_from_wheels(self, p):
        """Wheel powers {front_left: ..} (+ = wheel rolls forward) -> (forward in/s, left in/s, turn rad/s, CCW +)."""
        fl, fr = p.get("front_left", 0.0), p.get("front_right", 0.0)
        bl, br = p.get("back_left", 0.0), p.get("back_right", 0.0)
        V = self.max_speed
        k = (self.track + self.wheelbase) / 2
        if self.drive_type == "tank":
            l = (fl + bl) / (2 if self.drive_names.get("back_left") else 1)
            r = (fr + br) / (2 if self.drive_names.get("back_right") else 1)
            fwd, side, tw = (l + r) / 2 * V, 0.0, (r - l) * V / self.track
        else:
            fwd = (fl + fr + bl + br) / 4 * V
            side = (-fl + fr + bl - br) / 4 * V
            tw = (-fl + fr - bl + br) / 4 * V / k
        return fwd, side, max(-self.max_turn, min(self.max_turn, tw))

    def drive_step(self, dt):
        """Compute commanded chassis velocity from the drive motors and move toward it."""
        if self.dummy:
            tvx = tvy = tw = 0.0
        else:
            fwd, side, tw = self.chassis_from_wheels(
                {k: self._wheel_power(k) for k in ("front_left", "front_right", "back_left", "back_right")})
            tvx, tvy = rot(fwd, side, self.th)
        if getattr(self, "on_blocks", False):
            # Test bench: robot propped up on a box, the wheels spin in the air and the robot stays put
            self.block_wheels = {}
            for key in ("front_left", "front_right", "back_left", "back_right"):
                if self.drive_names.get(key):
                    self.block_wheels[key] = self._wheel_power(key) * self.max_speed      # in/s at the tread
            self.vx = self.vy = self.w = 0.0
            return
        self._cmd_vel = (tvx, tvy, tw)                 # what the motors drive the wheels toward
        a = min(1.0, dt / self.accel_time)
        self.vx += (tvx - self.vx) * a
        self.vy += (tvy - self.vy) * a
        self.w += (tw - self.w) * a
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.th = G.wrap_angle(self.th + self.w * dt)
        self._free_pose = (self.x, self.y, self.th)

    # ---------------- sensors that measure motion (they integrate what they feel, so they drift / slip)
    # Gyro: Control Hub IMU / Pinpoint: a small fixed bias (drift), scale error and noise on the turn rate.
    # Wheel encoders count wheel turns: when the robot is blocked (wall, flower, HIVE leg) the wheels keep turning
    # and slip, so the encoders keep counting (SLIP_SPIN of the speed the motors wanted; an estimate).
    # Pinpoint odometry pods roll on the tiles: they follow the real ground motion (also when pushed), with a
    # small scale error. All numbers are estimates (not measured on real parts).
    GYRO_BIAS_DPS = 0.012           # ~0.7 deg/min drift, sign random per robot
    GYRO_SCALE = 0.004              # turn 360 deg -> up to ~1.5 deg off
    GYRO_NOISE_DPS = 0.05
    POD_SCALE = 0.003
    SLIP_SPIN = 0.45               # ~4 x 312 rpm motors vs tile grip on a ~30 lb robot: wheels slip near half speed

    def power_up_sensors(self):
        """Robot switched on here: the IMU reads 0, the pinpoint (0, 0, 0)."""
        self.sensors_power_up()
        self.imu_offset = 0.0                     # IMU yaw the code's resetYaw() made zero
        self.odo_origin = (0.0, 0.0, 0.0)         # pinpoint pose (its own frame) its last reset made zero
        self.odo = [0.0, 0.0, 0.0]                # pinpoint pose (x, y, heading) relative to its reset

    def sensors_power_up(self):
        import random
        rng = random.Random(f"{self.alliance}:{self.cfg.get('name', '')}:imu")
        self.gyro = {"bias": math.radians(rng.gauss(0.0, self.GYRO_BIAS_DPS)), "scale": rng.gauss(0.0, self.GYRO_SCALE),
                     "pp_bias": math.radians(rng.gauss(0.0, self.GYRO_BIAS_DPS * 0.5)),
                     "pp_scale": rng.gauss(0.0, self.GYRO_SCALE * 0.5), "rng": rng,
                     "pod": (rng.gauss(0.0, self.POD_SCALE), rng.gauss(0.0, self.POD_SCALE))}
        self.odo_vel = (0.0, 0.0)
        self.imu_yaw = 0.0              # what the IMU has added up since power-up
        self.imu_rate = 0.0
        self.pp_track = [self.x, self.y, self.th]      # where the pinpoint last saw the robot (true pose)
        self.pp_pose = [0.0, 0.0, 0.0]                # the pinpoint's own pose estimate (field frame, from power-up)

    def _sense_motion(self, dt):
        g = self.gyro
        dth = G.wrap_angle(self.th - self.pp_track[2])
        if dt > 0:
            w = dth / dt
            self.imu_rate = w * (1 + g["scale"]) + g["bias"] + math.radians(g["rng"].gauss(0.0, self.GYRO_NOISE_DPS))
            self.imu_yaw = G.wrap_angle(self.imu_yaw + self.imu_rate * dt)
        # pinpoint: pods measure the ground motion in the robot frame, its own gyro the heading
        fwd, side = rot(self.x - self.pp_track[0], self.y - self.pp_track[1], -self.pp_track[2])
        fwd *= 1 + g["pod"][0]
        side *= 1 + g["pod"][1]
        h0 = self.pp_pose[2]
        self.pp_pose[2] = G.wrap_angle(h0 + dth * (1 + g["pp_scale"]) + g["pp_bias"] * dt)
        hm = h0 + G.wrap_angle(self.pp_pose[2] - h0) / 2
        ddx, ddy = rot(fwd, side, hm)
        self.pp_pose[0] += ddx
        self.pp_pose[1] += ddy
        self.pp_track = [self.x, self.y, self.th]
        ox, oy, oth = self.odo_origin
        rx, ry = rot(self.pp_pose[0] - ox, self.pp_pose[1] - oy, -oth)
        if dt > 0:
            self.odo_vel = ((rx - self.odo[0]) / dt, (ry - self.odo[1]) / dt)
        self.odo = [rx, ry, G.wrap_angle(self.pp_pose[2] - oth)]

    def pinpoint_frame(self):
        """The pinpoint's current pose estimate (field frame, from power-up): its resets are relative to this."""
        return tuple(self.pp_pose)

    def after_collisions(self, dt, prev):
        """Update encoders / odometry from the motion that actually happened."""
        px, py, pth = prev
        blocks = getattr(self, "on_blocks", False)
        if blocks:
            self.x, self.y, self.th = px, py, pth          # nothing pushes it off the box
        free = getattr(self, "_free_pose", None)       # where the drive alone would have taken it
        dx, dy = self.x - px, self.y - py
        dth = G.wrap_angle(self.th - pth)
        if dt > 0:
            self.vx, self.vy, self.w = dx / dt, dy / dt, dth / dt
        if free is not None and not blocks:
            # blocked: the wheels keep turning and slip, so they turn more than the robot moved
            fdx, fdy, fdth = free[0] - px, free[1] - py, G.wrap_angle(free[2] - pth)
            if math.hypot(fdx - dx, fdy - dy) > 1e-4 or abs(fdth - dth) > 1e-5:
                cv = getattr(self, "_cmd_vel", (0.0, 0.0, 0.0))   # stuck: the wheels spin up toward the motors' speed
                fdx, fdy, fdth = cv[0] * dt, cv[1] * dt, cv[2] * dt
                dx += (fdx - dx) * self.SLIP_SPIN
                dy += (fdy - dy) * self.SLIP_SPIN
                dth += (fdth - dth) * self.SLIP_SPIN
        fwd, side = rot(dx, dy, -self.th)
        k = (self.track + self.wheelbase) / 2
        if self.drive_type == "tank":
            wl = {"front_left": fwd - dth * self.track / 2, "back_left": fwd - dth * self.track / 2,
                  "front_right": fwd + dth * self.track / 2, "back_right": fwd + dth * self.track / 2}
        else:
            wl = {"front_left": fwd - side - dth * k, "front_right": fwd + side + dth * k,
                  "back_left": fwd + side - dth * k, "back_right": fwd - side + dth * k}
        if blocks:
            wl = {k: v * dt for k, v in getattr(self, "block_wheels", {}).items()}
        for key, dist in wl.items():
            n = self.drive_names.get(key)
            m = self.motors.get(n) if n else None
            if not m:
                continue
            ticks = dist / self.wheel_circ * self.drive_tpr * m.mount
            if self.mirrored_side != "none" and key.endswith(self.mirrored_side):
                ticks = -ticks
            m.raw_ticks += ticks
            m.raw_tps = ticks / dt if dt > 0 else 0.0
        # other motors and servos
        for m in self.motors.values():
            if not m.is_drive:
                m.update_free(dt)
        for s in self.servos.values():
            s.update(dt)
        # IMU and pinpoint feel the real motion (pushes by other robots too: see World.step)
        self._sense_motion(dt)

    def touching_wall(self, tol=0.6):
        for cx, cy in self.corners():
            if abs(cx) > G.FIELD_HALF - tol or abs(cy) > G.FIELD_HALF - tol:
                return True
        return False

    # ---------------- mechanisms helpers
    def motor_applied(self, name):
        """Mechanism motor output (+ = the mechanism's forward way), after direction / mounting / power limit."""
        m = self.motors.get(name)
        if not m:
            return 0.0
        m.applied = m.compute_applied()
        return m.output()

    def launcher_pitch(self, c):
        hood = c.get("hood")
        s = self.servos.get(hood) if hood else None
        if s and s.commanded is not None:
            lo, hi = float(c.get("pitch_min", 25)), float(c.get("pitch_max", 70))
            return math.radians(lo + (hi - lo) * s.phys)
        return math.radians(float(c.get("pitch", 45)))

    def flywheel_ratio(self, c):
        m = self.motors.get(c.get("motor", ""))
        if not m:
            return 1.0
        return max(0.0, min(1.0, abs(m.raw_tps) / max(1.0, m.max_tps)))
