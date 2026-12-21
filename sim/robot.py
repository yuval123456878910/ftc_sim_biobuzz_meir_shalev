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
        "mass_lb": 30.0,                   # robot weight: how fast it speeds up, how hard the wheels grip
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
# DC motors. goBILDA Yellow Jacket (5203) bare motor at 12 V: 6000 rpm free, 0.144 N*m stall torque, 9.2 A stall,
# 0.25 A free (goBILDA's spec). A gearbox multiplies the torque by its ratio (x GEAR_EFF for its losses) and divides
# the speed. Torque falls in a straight line from stall to free speed (back-EMF); the hub drives the motor with
# power x battery voltage. Inertias and losses are estimates.
BARE_RPM, BARE_STALL_NM, STALL_A, FREE_A, NOMINAL_V = 6000.0, 0.144, 9.2, 0.25, 12.0
GEAR_EFF = 0.88
# The hub's velocity loop (RUN_USING_ENCODER + setVelocity, and RUN_TO_POSITION): the SDK's default PIDF
# coefficients for REV hubs are P=10, I=3, D=0, F=0, in hub units (power 32767 = full, error in ticks/s; the
# integral adds up every HUB_LOOP_S). The integral's exact units in the firmware are not published: estimate.
HUB_PIDF = (10.0, 3.0, 0.0, 0.0)
HUB_LOOP_S = 0.05
POSITION_P = 5.0              # RUN_TO_POSITION: target speed (ticks/s) per tick of error (SDK default P = 5)
ACHIEVABLE = 0.85             # RUN_USING_ENCODER + setPower(p): the hub aims for p x 85 % of the max ticks/s


DRIVE_EFFICIENCY = 0.9         # the editor's "top speed" is 90 % of the motors' free speed
FLYWHEEL_J = 1.2e-4            # a ~0.25 kg, 4 in flywheel: ~2 s to full speed on a 6000 rpm motor
ROLLER_J = 3.0e-5              # an intake roller / compliant wheels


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
        self.max_tps = max_rpm / 60.0 * ticks_per_rev      # free speed at 12 V
        self.ticks_per_rev = ticks_per_rev
        self.target_velocity = None  # setVelocity (ticks/s)
        self.applied = 0.0          # duty cycle the hub sends (-1..1, motor sense) after its control mode
        self.is_drive = False
        self.mount = 1              # -1: mounted / wired backwards (shaft turns the other way for + power)
        self.power_limit = 1.0      # max output (1.0 = 100 %), e.g. a weak motor or a slipping belt
        self.spin_up = None         # seconds to reach speed at 12 V (sets the load's inertia), None = default
        self.load_j = 2.0e-4        # inertia on the output shaft (kg m^2); set per mechanism by the robot
        self.current = 0.0          # amps drawn
        self.v_batt = NOMINAL_V     # battery voltage the hub sees (set by the robot every step)
        self.pidf = HUB_PIDF
        self._integral = 0.0
        self._last_err = 0.0

    # ---- motor constants
    def free_rad(self):
        """Free speed of the output shaft at 12 V (rad/s)."""
        return max(1e-3, self.max_tps / max(1e-6, self.ticks_per_rev) * 2 * math.pi)

    def stall_nm(self):
        rpm = max(1.0, self.free_rad() * 60 / (2 * math.pi))
        return BARE_STALL_NM * (BARE_RPM / rpm) * (GEAR_EFF if rpm < BARE_RPM * 0.9 else 1.0)

    def inertia(self):
        if self.spin_up:      # editor's spin-up time: ~95 % of free speed in that time at 12 V (3 time constants)
            return max(1e-7, float(self.spin_up) / 3.0 * self.stall_nm() / self.free_rad())
        return self.load_j

    def output(self):
        """Mechanism drive (-1..1, mechanism sense): the duty cycle after mounting and power limit."""
        return self.applied * self.mount * self.power_limit

    def speed_ratio(self):
        """How fast the mechanism turns, as a share of the motor's free speed (mechanism sense)."""
        return self.raw_tps * self.mount / max(1.0, self.max_tps)

    def position(self):
        return int(round((self.raw_ticks - self.offset) * self.direction))

    # ---- the hub's control modes -> duty cycle
    def _velocity_loop(self, target, dt, limit=1.0):
        """Hub velocity PIDF to `target` ticks/s (code sense). Returns duty (code sense)."""
        P, I, D, F = self.pidf
        v = self.raw_tps * self.direction
        err = target - v
        self._integral += err * dt / HUB_LOOP_S
        i_max = 32767.0 / max(1e-6, I) if I > 0 else 0.0          # anti-windup: the I term alone is at most full
        self._integral = max(-i_max, min(i_max, self._integral))
        d = (err - self._last_err) / dt * HUB_LOOP_S if dt > 0 else 0.0
        self._last_err = err
        out = (P * err + I * self._integral + D * d + F * target) / 32767.0
        return max(-limit, min(limit, out))

    def compute_applied(self, dt=0.0):
        p = self.power
        if self.mode == "STOP_AND_RESET_ENCODER":
            self.offset = self.raw_ticks
            self._integral = 0.0
            return 0.0
        if self.mode == "RUN_TO_POSITION":
            err = self.target - self.position()
            lim = min(1.0, abs(p))
            if abs(err) <= self.target_tolerance or lim == 0.0:
                self._integral = 0.0
                return 0.0
            vt = max(-lim * self.max_tps, min(lim * self.max_tps, getattr(self, "pos_p", POSITION_P) * err))
            return self._velocity_loop(vt, dt, lim) * self.direction
        if self.mode == "RUN_USING_ENCODER":
            vt = self.target_velocity if self.target_velocity is not None else p * ACHIEVABLE * self.max_tps
            if vt == 0.0 and self.target_velocity is None:
                self._integral = 0.0
                return 0.0                  # setPower(0): the motor is off (brake / float), not held at 0 speed
            return self._velocity_loop(vt, dt) * self.direction
        return max(-1.0, min(1.0, p)) * self.direction

    def busy(self):
        return self.mode == "RUN_TO_POSITION" and abs(self.target - self.position()) > self.target_tolerance

    # ---- physics of a motor turning its own load (not the drive: the robot moves those)
    def torque_at(self, duty, omega):
        """Shaft torque (N m) at this duty (-1..1, after power limit) and speed (rad/s), and the current (A)."""
        ts, wf = self.stall_nm(), self.free_rad()
        if duty == 0.0 and not self.zero_power_brake:
            return -math.copysign(ts * FREE_A / STALL_A, omega) if abs(omega) > 1e-3 else 0.0, 0.0
        x = duty * self.v_batt / NOMINAL_V - omega / wf      # (V - back-EMF) / 12 V, the winding sees this
        return ts * x, (STALL_A * abs(x) if duty != 0.0 else 0.0)

    def update_free(self, dt, load_torque=0.0):
        """Non-drive motor: torque from the motor curve speeds up / slows down its load (exact for the straight
        torque line, so it is stable for light loads too)."""
        self.applied = self.compute_applied(dt)
        duty = self.applied * self.power_limit
        J = self.inertia()
        w = self.raw_tps / self.ticks_per_rev * 2 * math.pi
        ts, wf = self.stall_nm(), self.free_rad()
        if duty == 0.0 and not self.zero_power_brake:            # FLOAT: coasts, only friction slows it
            fr = ts * FREE_A / STALL_A + abs(load_torque)
            dw = fr / J * dt
            w = 0.0 if abs(w) <= dw else w - math.copysign(dw, w)
            self.current = 0.0
        else:
            b = ts / wf                                           # back-EMF: torque lost per rad/s
            a = ts * duty * self.v_batt / NOMINAL_V - load_torque
            w_inf = a / b
            w = w_inf + (w - w_inf) * math.exp(-b * dt / J)
            self.current = STALL_A * abs(duty * self.v_batt / NOMINAL_V - w / wf) if duty != 0.0 else 0.0
        self.raw_tps = w / (2 * math.pi) * self.ticks_per_rev
        self.raw_ticks += self.raw_tps * dt


# Servos. A position servo turns toward its target at its top speed (travel_time for the full 0..1 range), slowing
# down over the last few degrees (its own position loop); a CR servo speeds up to its new power in ~CR_RAMP_S and
# ignores tiny powers (deadband). The default travel_time is a REV Smart Servo: 270 deg at ~0.17 s/60 deg on the
# hub's 5 V = ~0.8 s. Estimates, not measured.
SERVO_SLOW_ZONE = 0.04          # last part of the range (0..1) where the servo slows down
CR_RAMP_S = 0.06
CR_DEADBAND = 0.03
SERVO_TRAVEL_S = 0.8


# The hub's default servo pulse range (PwmControl.PwmRange.defaultRange): position 0 = 600 us, 1 = 2400 us.
# The simulated servo's travel is for this range; another range (setPwmRange) moves it further or less.
PWM_DEFAULT_US = (600.0, 2400.0)


class ServoState:
    def __init__(self, name, continuous=False):
        self.name = name
        self.continuous = continuous
        self.position = 0.5 if not continuous else 0.0
        self.commanded = None
        self.power = 0.0            # CR servo: what the code set
        self.actual_power = 0.0     # CR servo: what the wheel really does (ramps, deadband)
        self.direction = 1
        self.scale = (0.0, 1.0)
        self.pwm = PWM_DEFAULT_US    # pulse range (us) for positions 0..1: ServoImplEx.setPwmRange
        self.actual = 0.5           # moves toward commanded at finite speed
        self.mount = 1              # -1: mounted backwards (horn turns the other way)
        self.travel_time = SERVO_TRAVEL_S    # seconds for the full 0..1 range
        self.power_limit = 1.0      # CR servo max output

    @property
    def phys(self):
        """Where the horn really is (0..1), after mounting direction."""
        return self.actual if self.mount == 1 else 1.0 - self.actual

    @property
    def phys_power(self):
        """CR servo: what the wheel really gets."""
        return self.actual_power * self.mount * self.power_limit

    def update(self, dt):
        if self.continuous:
            tgt = 0.0 if abs(self.power) < CR_DEADBAND else self.power
            self.actual_power += (tgt - self.actual_power) * min(1.0, dt / CR_RAMP_S)
            return
        if self.commanded is None:
            return
        err = self.commanded - self.actual
        top = dt / max(0.02, self.travel_time)                     # full speed, per step
        step = min(top, abs(err) / SERVO_SLOW_ZONE * top) if abs(err) < SERVO_SLOW_ZONE else top
        step = max(step, min(abs(err), 1e-4))
        self.actual = self.commanded if abs(err) <= step else self.actual + math.copysign(step, err)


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
        self.max_speed = float(d["max_speed"])         # editor: 90 % of the drive motors' free speed at 12 V
        self.track = float(d.get("track_width", 14.0))
        self.wheelbase = float(d.get("wheel_base", 12.0))
        self.wheel_circ = math.pi * float(d.get("wheel_diameter", 4.09))
        self.mass = max(1.0, float(d.get("mass_lb", 30.0))) * 0.4536     # kg
        L, Wd = float(size["length"]) * self.IN, float(size["width"]) * self.IN
        self.inertia_z = self.mass * (L * L + Wd * Wd) / 12.0               # a solid box (kg m^2)
        self.n_wheels = max(1, sum(1 for k in self.WHEEL_KEYS if d["motors"].get(k)))
        self.v_batt = getattr(self, "v_batt", self.BATTERY_V)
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
        wheel_rpm = self.max_speed / (self.wheel_circ * DRIVE_EFFICIENCY) * 60.0     # the motors' free rpm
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
        # what each mechanism motor turns (inertia on its output shaft, kg m^2; estimates). The editor's
        # spin-up time overrides it (see MotorState.inertia)
        for c in self.components:
            m = self.motors.get(c.get("motor", "")) if c["type"] in ("intake", "launcher") else None
            if m is not None:
                m.load_j = FLYWHEEL_J if c["type"] == "launcher" else ROLLER_J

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
            sv.travel_time = float(ss.get("travel_time", SERVO_TRAVEL_S))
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
            s.pwm = PWM_DEFAULT_US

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
    def _wheel_power(self, key, dt=0.0):
        """Duty cycle a drive wheel's motor gets (-1..1, + = wheel rolls forward), after the hub's control mode."""
        n = self.drive_names.get(key)
        m = self.motors.get(n) if n else None
        if not m:
            return 0.0
        m.applied = m.compute_applied(dt)
        p = m.output()
        if self.mirrored_side != "none" and key.endswith(self.mirrored_side):
            p = -p            # motor turns its shaft forward, but the wheel goes backward
        return p

    WHEEL_KEYS = ("front_left", "front_right", "back_left", "back_right")

    def wheel_rows(self):
        """Wheel surface speed (in/s, + = forward) = row . (forward in/s, left in/s, turn rad/s)."""
        if self.drive_type == "tank":
            h = self.track / 2
            return {"front_left": (1, 0, -h), "back_left": (1, 0, -h), "front_right": (1, 0, h), "back_right": (1, 0, h)}
        k = (self.track + self.wheelbase) / 2
        return {"front_left": (1, -1, -k), "front_right": (1, 1, k), "back_left": (1, 1, -k), "back_right": (1, -1, k)}

    def chassis_from_wheels(self, p):
        """Wheel powers -> the speed the robot would settle at with no load (forward in/s, left in/s, turn rad/s).
        Only for display (Test bench); the robot itself moves by the wheel forces (drive_step)."""
        fl, fr = p.get("front_left", 0.0), p.get("front_right", 0.0)
        bl, br = p.get("back_left", 0.0), p.get("back_right", 0.0)
        V = self.max_speed
        k = (self.track + self.wheelbase) / 2
        if self.drive_type == "tank":
            l = (fl + bl) / (2 if self.drive_names.get("back_left") else 1)
            r = (fr + br) / (2 if self.drive_names.get("back_right") else 1)
            return (l + r) / 2 * V, 0.0, (r - l) * V / self.track
        return ((fl + fr + bl + br) / 4 * V, (-fl + fr + bl - br) / 4 * V, (-fl + fr - bl + br) / 4 * V / k)

    # Drive physics. Each wheel's motor gives a torque from its curve at the wheel's speed; the tread pushes the
    # robot with torque / wheel radius, up to what the tires can grip (GRIP x the weight on that wheel), past
    # that the wheel slips. Mecanum rollers and tiles cost ROLLING x the weight. Estimates, not measured.
    GRIP = 0.9
    ROLLING = 0.08
    BATTERY_V = 12.8               # REV 12 V NiMH, charged, open circuit
    BATTERY_R = 0.07               # battery + wires + hub (ohm)
    IN = 0.0254                      # m per inch

    def wheel_force(self, key, duty, s_in):
        """(force N along the wheel, slipping?, wheel surface speed in/s, current A) for a drive wheel."""
        n = self.drive_names.get(key)
        m = self.motors.get(n) if n else None
        if m is None:
            return 0.0, False, s_in, 0.0
        r_m = self.wheel_circ / (2 * math.pi) * self.IN
        wf = m.free_rad()
        tq, amps = m.torque_at(duty, s_in * self.IN / r_m)
        f = tq / r_m
        grip = self.GRIP * self.mass * 9.81 / max(1, self.n_wheels)
        if abs(f) <= grip:
            return f, False, s_in, amps
        # slipping: the wheel spins up until the motor's torque equals what the tires can grip
        g = math.copysign(grip, f)
        if duty == 0.0 and not m.zero_power_brake:
            return g, True, s_in, amps
        x = g * r_m / m.stall_nm()
        s_slip = (duty * m.v_batt / 12.0 - x) * wf * r_m / self.IN
        return g, True, s_slip, STALL_A * abs(x) if duty != 0.0 else 0.0

    def drive_step(self, dt):
        """Move the robot by the forces its drive wheels make (and what friction takes away)."""
        duty = {k: (0.0 if self.dummy else self._wheel_power(k, dt)) for k in self.WHEEL_KEYS}
        self._wheel_duty = duty
        if getattr(self, "on_blocks", False):
            # Test bench: robot propped up on a box, the wheels spin freely in the air and the robot stays put
            self.block_wheels = {}
            for key in self.WHEEL_KEYS:
                n = self.drive_names.get(key)
                m = self.motors.get(n) if n else None
                if m:
                    self.block_wheels[key] = duty[key] * m.v_batt / 12.0 * m.free_rad() * \
                        self.wheel_circ / (2 * math.pi)                         # in/s at the tread, no load
            self.vx = self.vy = self.w = 0.0
            return
        rows = self.wheel_rows()
        fwd, side = rot(self.vx, self.vy, -self.th)
        self.wheel_force_n = {}                     # N, + = pushes the robot forward along the wheel (overlay)
        Q = [0.0, 0.0, 0.0]                        # force forward, force left (N), torque (N m)
        amps = 0.0
        for key in self.WHEEL_KEYS:
            if not self.drive_names.get(key):
                continue
            row = rows[key]
            s = row[0] * fwd + row[1] * side + row[2] * self.w
            f, _, _, a = self.wheel_force(key, duty[key], s)
            self.wheel_force_n[key] = f
            amps += a
            Q[0] += f * row[0]
            Q[1] += f * row[1]
            Q[2] += f * row[2] * self.IN
        self.drive_amps = amps
        # rolling / roller friction against the motion
        W = self.mass * 9.81
        for i, v in ((0, fwd), (1, side)):
            Q[i] -= self.ROLLING * W * math.tanh(v / 2.0)
        Q[2] -= self.ROLLING * W * (self.track + self.wheelbase) / 4 * self.IN * math.tanh(self.w / 0.1)
        if self.drive_type == "tank":
            Q[1] = -self.GRIP * W * math.tanh(side / 0.5)      # wheels don't slide sideways
        fwd += Q[0] / self.mass / self.IN * dt
        side += Q[1] / self.mass / self.IN * dt
        self.w += Q[2] / self.inertia_z * dt
        self.vx, self.vy = rot(fwd, side, self.th)
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.th = G.wrap_angle(self.th + self.w * dt)
        self._free_pose = (self.x, self.y, self.th)

    # ---------------- sensors that measure motion (they integrate what they feel, so they drift / slip)
    # Gyro: Control Hub IMU / Pinpoint: a small fixed bias (drift), scale error and noise on the turn rate.
    # Wheel encoders count wheel turns: a wheel that pushes harder than the tires grip (blocked by a wall, or
    # flooring it from a stop) slips and spins faster than the robot moves (see wheel_force).
    # Pinpoint odometry pods roll on the tiles: they follow the real ground motion (also when pushed), with a
    # small scale error. All numbers are estimates (not measured on real parts).
    GYRO_BIAS_DPS = 0.012           # ~0.7 deg/min drift, sign random per robot
    GYRO_SCALE = 0.004              # turn 360 deg -> up to ~1.5 deg off
    GYRO_NOISE_DPS = 0.05
    POD_SCALE = 0.003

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
        self.imu_th0 = self.th          # true heading at power-up (IMU heading on the field = imu_th0 + imu_yaw)
        self.imu_rate = 0.0
        self.pp_track = [self.x, self.y, self.th]      # where the pinpoint last saw the robot (true pose)
        self.pp_pose = [0.0, 0.0, 0.0]                # the pinpoint's own pose estimate (field frame, from power-up)

    def _sense_motion(self, dt):
        g = self.gyro
        dth = G.wrap_angle(self.th - self.pp_track[2])
        if dt > 0:
            w = dth / dt
            self.imu_rate = w * (1 + g["scale"]) + g["bias"] + math.radians(g["rng"].gauss(0.0, self.GYRO_NOISE_DPS))
            self.imu_rate = float(self.imu_rate)
            self.imu_yaw = float(G.wrap_angle(self.imu_yaw + self.imu_rate * dt))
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
        self.odo = [float(rx), float(ry), float(G.wrap_angle(self.pp_pose[2] - oth))]

    def pinpoint_frame(self):
        """The pinpoint's current pose estimate (field frame, from power-up): its resets are relative to this."""
        return tuple(self.pp_pose)

    def after_collisions(self, dt, prev):
        """Update encoders / odometry from the motion that actually happened."""
        px, py, pth = prev
        blocks = getattr(self, "on_blocks", False)
        if blocks:
            self.x, self.y, self.th = px, py, pth          # nothing pushes it off the box
        dx, dy = self.x - px, self.y - py
        dth = G.wrap_angle(self.th - pth)
        if dt > 0:
            self.vx, self.vy, self.w = dx / dt, dy / dt, dth / dt
        # each wheel turns with the ground under it, unless it pushes harder than the tires grip: then it slips
        fwd, side = rot(self.vx, self.vy, -self.th)
        duty = getattr(self, "_wheel_duty", {})
        wl = {}
        for key, row in self.wheel_rows().items():
            s = row[0] * fwd + row[1] * side + row[2] * self.w
            _, slip, s_wheel, _ = self.wheel_force(key, duty.get(key, 0.0), s)
            wl[key] = s_wheel * dt
        self.wheel_slip = {k: abs(v / dt - (rw[0] * fwd + rw[1] * side + rw[2] * self.w)) > 0.5
                           for (k, v), rw in zip(wl.items(), self.wheel_rows().values())} if dt > 0 else {}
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
        # battery: sags with the current everything draws (open-circuit BATTERY_V, internal resistance BATTERY_R)
        amps = getattr(self, "drive_amps", 0.0) + sum(m.current for m in self.motors.values() if not m.is_drive)
        self.v_batt = max(7.0, self.BATTERY_V - self.BATTERY_R * amps)
        for m in self.motors.values():
            m.v_batt = self.v_batt
            if m.is_drive and dt > 0:
                m.current = 0.0
        if dt > 0:
            for key in self.WHEEL_KEYS:
                n = self.drive_names.get(key)
                if n and n in self.motors:
                    rw = self.wheel_rows()[key]
                    _, _, _, a = self.wheel_force(key, duty.get(key, 0.0), rw[0] * fwd + rw[1] * side + rw[2] * self.w)
                    self.motors[n].current = a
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
        """Mechanism motor drive (+ = the mechanism's forward way), after direction / mounting / power limit."""
        m = self.motors.get(name)
        return m.output() if m else 0.0

    def motor_speed(self, name):
        """How fast a mechanism motor really turns (share of its free speed, + = the mechanism's forward way)."""
        m = self.motors.get(name)
        return m.speed_ratio() if m else 0.0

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
        return max(0.0, min(1.2, abs(m.raw_tps) / max(1.0, m.max_tps)))   # a full battery can beat 12 V
