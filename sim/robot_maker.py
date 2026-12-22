"""Makes a robot config from a team's own code, so any team can run its OpModes without typing device names.

    cfg, notes = robot_from_code("opmodes/TeamCode", "Team 12345")

What the code says for sure: the device names, their types and the motor directions. What is worked out from the
names (of the device or of the variable it is stored in): which motors are the wheels, the intake and the
shooter. What the code can't say (size, weight, where each sensor sits) keeps the default robot's values: set
those in the Robot Editor.

Directions: the wheels are mounted so that every wheel rolls FORWARD on + power with the code's setDirection()
calls, like on the team's real robot (they set them so that it drives straight).
"""
import copy
import os
import re

from .robot import (DEFAULT_CONFIG, _CLASS_TYPES, _MAPPING_TYPES, add_device, normalize_component)

_COMMENT = re.compile(r'("(?:\\.|[^"\\\n])*")|//[^\n]*|/\*.*?\*/', re.S)
_NAME = r'("(?:[^"\\\n])+"|[A-Za-z_][\w.]*)'
_VAR = r'(?:(?:this\s*\.\s*)?([A-Za-z_]\w*)\s*=\s*(?:\(\s*[\w.]+\s*\)\s*)?)?'
_GET = re.compile(_VAR + r'[\w.]*?\.\s*(?:get|tryGet)\s*\(\s*(?:[\w.]+\.)?([A-Z]\w*)\.class\s*,\s*' + _NAME + r'\s*\)')
_PYGET = re.compile(_VAR + r'[\w.]*hardwareMap\s*\.\s*(?:get|tryGet)\s*\(\s*([A-Z]\w*)\s*,\s*' + _NAME + r'\s*\)')
_MAP = re.compile(_VAR + r'[\w.]*?\.\s*(' + "|".join(_MAPPING_TYPES) + r')\s*\.\s*get\s*\(\s*' + _NAME + r'\s*\)')
_STR = re.compile(r'\bString\s+([A-Za-z_]\w*)\s*=\s*"([^"\\\n]+)"')
_DIRCONST = re.compile(r'\bDirection\s+([A-Za-z_]\w*)\s*=\s*[\w.]*\b(FORWARD|REVERSE)\b')
_SETDIR = re.compile(r'\b([A-Za-z_]\w*)\s*\.\s*setDirection\s*\(\s*([\w.]+)\s*\)')
# motor("frontLeft", true) with a helper that does setDirection(reversed ? REVERSE : FORWARD)
_HELPER = re.compile(r'\b\w+\s*\(\s*(?:\w+\s*,\s*)?"([^"\\\n]+)"\s*,\s*(true|false)\s*\)')
_HELPER_DIR = re.compile(r'setDirection\s*\([^;]*\?\s*[\w.]*\b(FORWARD|REVERSE)\s*:')
_LITERAL = re.compile(r'"([A-Za-z][\w \-]{0,30})"')

TYPES = dict(_CLASS_TYPES, BNO055IMU="imu", BNO055IMUImpl="imu", SparkFunOTOS="odometry", AndyMarkTOF="distance",
             Limelight3A="camera")
_NOT_WHEEL = ("slide", "lift", "arm", "elev", "claw", "grab", "wrist", "intake", "roller", "collect", "shoot", "shot",
              "fly", "launch", "outtake", "turret", "hood", "feed", "spin", "index", "transfer", "convey", "belt",
              "climb", "hang", "winch", "exten", "pivot", "encoder", "odo", "deadwheel", "perp", "servo", "kick", "gate",
              "hopper", "tail", "hand", "bucket", "sensor", "cam", "led", "light", "linear", "viper")
_SHOOTER = ("shoot", "flywheel", "fly_wheel", "launch", "outtake")
_INTAKE = ("intake", "collect", "roller", "gecko")
_FEEDER = ("feed", "windmill", "kick", "index", "trigger", "push", "transfer", "loader", "gate", "stopper")
_SHORT = {"fl": "front_left", "lf": "front_left", "fr": "front_right", "rf": "front_right", "bl": "back_left",
          "lb": "back_left", "rl": "back_left", "lr": "back_left", "br": "back_right", "rb": "back_right",
          "rr": "back_right"}
_FILLER = {"motor", "motors", "drive", "driver", "wheel", "m", "dt", "chassis", "mtr", "dc", "mecanum", "base", "the"}
WHEELS = ("front_left", "front_right", "back_left", "back_right")


def _words(name):
    s = re.sub(r"([a-z0-9])([A-Z])", r"\1 \2", name)
    s = re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1 \2", s)
    return [w for w in re.split(r"[^A-Za-z]+", s.lower()) if w]


def wheel_of(name):
    """'leftFront', 'fl', 'back_right_drive' -> front_left ...; 'left_drive' -> left; None: not a wheel."""
    if not name:
        return None
    low = name.lower()
    if any(w in low for w in _NOT_WHEEL):
        return None
    words = [w for w in _words(name) if w not in _FILLER]
    if len(words) == 1 and words[0] in _SHORT:
        return _SHORT[words[0]]
    joined = "".join(words)
    side = "left" if "left" in joined else "right" if "right" in joined else None
    if side is None and len(words) == 2 and words[0] in ("front", "back", "rear") and words[1] in ("l", "r"):
        side = "left" if words[1] == "l" else "right"
    if side is None:
        return None
    end = "front" if "front" in joined else "back" if ("back" in joined or "rear" in joined) else None
    rest = re.sub("left|right|front|back|rear", "", joined)
    if len(rest) > 2 and rest not in _FILLER:
        return None                                  # leftSomethingElse: not clearly a wheel
    return f"{end}_{side}" if end else side


def _strip_comments(src):
    return _COMMENT.sub(lambda m: m.group(1) or " ", src)


def read_code(folder):
    """[{"file", "devices": [(type, name, variable)], "directions": {variable: -1 | 1}, "literals": [names]}]"""
    texts = []
    for root, dirs, files in os.walk(folder):
        dirs[:] = sorted(d for d in dirs if not d.startswith(".") and d != "__pycache__")
        for f in sorted(files):
            if f.endswith((".java", ".py")):
                try:
                    with open(os.path.join(root, f), encoding="utf-8", errors="replace") as fh:
                        texts.append((os.path.join(root, f), _strip_comments(fh.read()) if f.endswith(".java") else fh.read()))
                except OSError:
                    continue
    all_str, all_dir = {}, {}
    for _, t in texts:                                # constants used from other files (Names.LEFT_FRONT)
        all_str.update(_STR.findall(t))
        all_dir.update(_DIRCONST.findall(t))
    out = []
    for path, t in texts:
        strs, dirs_ = dict(all_str, **dict(_STR.findall(t))), dict(all_dir, **dict(_DIRCONST.findall(t)))

        def name_of(tok):
            return tok[1:-1] if tok.startswith('"') else strs.get(tok.split(".")[-1])
        dev = []
        for rx in ((_GET,) if path.endswith(".java") else (_PYGET,)):
            dev += [(TYPES.get(c), name_of(n), v) for v, c, n in rx.findall(t)]
        dev += [(_MAPPING_TYPES[m], name_of(n), v) for v, m, n in _MAP.findall(t)]
        dirs2 = {}
        for v, d in _SETDIR.findall(t):
            d = d.split(".")[-1]
            d = d if d in ("FORWARD", "REVERSE") else dirs_.get(d)
            if d:
                dirs2[v] = -1 if d == "REVERSE" else 1
        hd = _HELPER_DIR.search(t)
        by_name = {}
        if hd:
            when_true = -1 if hd.group(1) == "REVERSE" else 1
            by_name = {n: when_true if v == "true" else -when_true for n, v in _HELPER.findall(t)}
        out.append({"file": path, "by_name": by_name, "devices": [x for x in dev if x[0] and x[1]], "directions": dirs2,
                    "literals": _LITERAL.findall(t) if "DcMotor" in t else []})
    return out


def _find_wheels(files, prefer):
    """({front_left: (name, direction)}, file) from the file that names the most wheels."""
    best, best_score, best_file = {}, 0, None
    for f in files:
        w = {}
        for t, name, var in f["devices"]:
            if t == "motor":
                k = wheel_of(name) or wheel_of(var)
                if k and k not in w:
                    w[k] = (name, f["directions"].get(var))
        if len(w) < 2:                                # motors made in a helper: motor("frontLeft", false)
            for name in f["literals"]:
                k = wheel_of(name)
                if k in WHEELS and k not in w:
                    w[k] = (name, f["by_name"].get(name))
            if len([k for k in w if k in WHEELS]) < 4:
                w = {k: v for k, v in w.items() if any(v[0] == n for _, n, _ in f["devices"])}
        corners = [k for k in w if k in WHEELS]
        score = 10 * (4 if len(corners) == 4 else 2 if ("left" in w and "right" in w) or len(corners) >= 2 else 0)
        score += 3 * sum(1 for v in w.values() if v[1]) + (15 if os.path.basename(f["file"]) in prefer else 0) * bool(score)
        if score > best_score:
            best, best_score, best_file = w, score, f["file"]
    if len([k for k in best if k in WHEELS]) == 4:
        return {k: best[k] for k in WHEELS}, best_file
    if "left" in best and "right" in best:
        return {"front_left": best["left"], "front_right": best["right"]}, best_file
    for a, b in (("front_left", "front_right"), ("back_left", "back_right")):
        if a in best and b in best:
            return {"front_left": best[a], "front_right": best[b]}, best_file
    return {}, None


def robot_from_code(folder, name, prefer=()):
    """(config, notes) for the code in `folder`. prefer: file names of the OpModes to take the wheels from.
    notes: sentences telling the team what was understood and what to check."""
    files = read_code(folder)
    wheels, wfile = _find_wheels(files, {os.path.basename(p) for p in prefer})
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    cfg["name"] = name
    cfg["components"] = []
    d = cfg["drive"]
    notes = []
    used = set()
    ms = cfg["motor_settings"]
    if wheels:
        d["type"] = "mecanum" if len(wheels) == 4 else "tank"
        d["motors"] = {k: wheels[k][0] if k in wheels else "" for k in WHEELS}
        used |= {v[0] for v in wheels.values()}
        known = {k: v[1] for k, v in wheels.items() if v[1]}
        if known:
            dirs = {k: known.get(k, 1) for k in wheels}
            rev = {s: sum(1 for k, v in dirs.items() if k.endswith(s) and v < 0) for s in ("left", "right")}
            side = "none" if not (rev["left"] or rev["right"]) else "right" if rev["right"] > rev["left"] else "left"
            for k, v in dirs.items():                 # the odd motor out is mounted the other way
                if v * (-1 if k.endswith(side) else 1) < 0:
                    ms.setdefault(wheels[k][0], {})["reversed"] = True
        else:
            side = "left"
            notes.append("Your code never sets the wheel directions, so the left wheels are mounted mirrored like on most "
                         "robots. If it drives wrong, change it in Robot Editor > Motors.")
        d["mirrored_side"], d["left_side_mirrored"] = side, side == "left"
        notes.insert(0, f"Wheels ({'4, mecanum' if len(wheels) == 4 else '2, tank drive'}): "
                     + ", ".join(v[0] for v in wheels.values()) + f" (from {os.path.basename(wfile)})")
    else:
        d["motors"] = {k: "" for k in WHEELS}
        notes.append("Could not tell which motors are the wheels from their names: pick them in Robot Editor > Motors.")
    found = {}
    for f in files:
        for t, n, var in f["devices"]:
            e = found.setdefault(n, [t, set()])
            e[1].add(var or "")
            if t == "crservo" or (t == "color" and e[0] == "distance"):
                e[0] = t                               # used as both: the more special one

    def like(n, words):
        return any(w in x.lower() for x in [n] + sorted(found[n][1]) for w in words)
    motors = [n for n, (t, _) in found.items() if t == "motor" and n not in used]
    servos = [n for n, (t, _) in found.items() if t in ("servo", "crservo")]
    shooter = next((n for n in motors if like(n, _SHOOTER)), None)
    intake = next((n for n in motors if n != shooter and like(n, _INTAKE)), None)
    feeder = next((n for n in servos if like(n, _FEEDER)), None)
    hood = next((n for n in servos if n != feeder and like(n, ("hood",))), None)
    for n, (t, _) in found.items():
        if n not in used:
            add_device(cfg, t, n)
    if intake:
        cfg["components"].append(normalize_component({"type": "intake", "name": "intake mechanism", "pos": [9.0, 0.0, 1.5],
                                                      "motor": intake, "width": 12.0}))
        notes.append(f"Intake motor: {intake} (in front)")
    if shooter:
        cfg["components"].append(normalize_component(
            {"type": "launcher", "name": "launcher mechanism", "pos": [-3.0, 0.0, 14.0], "pitch": 50.0, "motor": shooter,
             "feeder": feeder or "", "hood": hood or "", "max_speed": 794.0}))       # 4 in wheel on a 6000 rpm motor
        ms.setdefault(shooter, {}).update({"max_rpm": 6000.0, "ticks_per_rev": 28.0})
        notes.append(f"Shooter motor: {shooter} (shoots forward), feeder: "
                     + (feeder or "none found, so it shoots whenever the flywheel is fast"))
    rest = [n for n, (t, _) in found.items() if n not in used | {shooter, intake, feeder, hood}]
    if rest:
        notes.append("Also added: " + ", ".join(rest))
    return cfg, notes
