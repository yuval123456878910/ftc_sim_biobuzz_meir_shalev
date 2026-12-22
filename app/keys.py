"""How the simulator reads letter and number keys.

Ursina reads letters and numbers by the key's POSITION (Panda3D "raw" keys), so W drives forward even while a
Hebrew or other keyboard layout is active. On some computers (some Linux setups, remote desktops, virtual
machines, Macs) the raw key codes are mapped wrongly: pressing W arrives as another key, and the keys look
shuffled. Then the letter the keyboard types is right, so the simulator reads that instead.

    mode "position": raw keys (default; layout-proof)
    mode "letter":   the typed letter (right on any computer, but needs an English layout active)

The mode switches to "letter" by itself when a key's raw code and its typed letter disagree a few times
(that can only happen when the raw codes are wrong, because with a non-English layout the typed character
isn't a Latin letter at all). F3 switches by hand. The last keys pressed are shown by F4 (key test).
"""
from direct.showbase.ShowBase import ShowBase  # noqa: F401  (Panda3D event names)
from panda3d.core import ClockObject

from ursina import main as _um

KEYS = _um.keyboard_keys          # '1234567890qwertyuiopasdfghjklzxcvbnm'
MODIFIERS = ("control-", "shift-", "alt-")


class KeyReader:
    def __init__(self, app, on_note=None):
        self.app = app
        self.on_note = on_note or (lambda text: None)
        self.mode = "position"
        self.auto = True                       # switch to "letter" by itself when the raw codes look wrong
        self.match = self.mismatch = 0
        self.pending = {}                      # frame -> {"raw": key, "typed": key}
        self.recent = []                       # (raw, typed) of the last presses, for the key test
        self._orig_input = app.input
        self._orig_up = app.input_up
        self._orig_hold = app.input_hold
        self._held = set()                     # letters the simulator thinks are down (to release on a switch)
        for e in KEYS:
            app.accept(f"raw-{e}", self._raw_down, [e])
            app.accept(f"raw-{e}-up", self._raw_up, [e])
            app.accept(f"raw-{e}-repeat", self._raw_hold, [e])
        app.accept("buttonDown", self._down)
        app.accept("buttonUp", self._up)
        app.accept("buttonHold", self._hold)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _plain(key):
        k = key
        for p in MODIFIERS:
            k = k.replace(p, "")
        return k

    def _frame(self):
        return ClockObject.getGlobalClock().getFrameCount()

    def _compare(self, raw=None, typed=None):
        """Raw code and typed character of the same press (same frame) are compared once the frame is over."""
        f = self._frame()
        for old in sorted(k for k in self.pending if k < f):
            self._judge(self.pending.pop(old))
        p = self.pending.setdefault(f, {})
        if raw is not None:
            p.setdefault("raw", raw)
        if typed is not None:
            p.setdefault("typed", typed)

    def _judge(self, p):
        raw, typed = p.get("raw"), p.get("typed")
        if typed is None:
            return                              # no typed character (dead key ...): nothing to compare
        self.recent = (self.recent + [(raw or "?", typed)])[-6:]
        if not typed.isascii():
            return                              # another layout (Hebrew ...): the raw codes are the right ones
        if raw == typed:
            self.match += 1
        elif typed in KEYS or raw is not None:
            # W typed but no raw W (or a raw letter for a key that types "[" ...): the raw codes are wrong
            self.mismatch += 1
            if self.auto and self.mode == "position" and self.mismatch >= 2 and self.mismatch > self.match:
                self.set_mode("letter", auto=True)

    def set_mode(self, mode, auto=False):
        if mode == self.mode:
            return
        for k in list(self._held):              # let go of whatever was held the old way
            self._orig_up(k, True)
        self._held.clear()
        self.mode = mode
        if mode == "letter":
            self.on_note("Keys: this computer's raw key codes are wrong, so the simulator now reads the letter "
                         "each key types (keep an English keyboard layout on). F3 switches back."
                         if auto else "Keys read by the letter they type (English layout needed). F3 switches back.")
        else:
            self.on_note("Keys read by their position (works with any layout). F3 switches to letters.")

    def toggle(self):
        self.auto = False
        self.set_mode("letter" if self.mode == "position" else "position")

    # ------------------------------------------------------------------ raw (position)
    def _raw_down(self, e):
        self._compare(raw=e)
        if self.mode == "position":
            self._held.add(e)
            self._orig_input(e, True)

    def _raw_up(self, e):
        if self.mode == "position":
            self._held.discard(e)
            self._orig_up(e, True)

    def _raw_hold(self, e):
        if self.mode == "position":
            self._orig_hold(e, True)

    # ------------------------------------------------------------------ typed (letter)
    def _down(self, key):
        k = self._plain(key)
        if k in KEYS:
            self._compare(typed=k)
            if self.mode == "letter":
                self._held.add(k)
                self._orig_input(k, True)
            return
        if "mouse" not in key and len(k) == 1:
            self._compare(typed=k)               # a character of another layout, or punctuation
        self._orig_input(key)

    def _up(self, key):
        k = self._plain(key)
        if k in KEYS:
            if self.mode == "letter":
                self._held.discard(k)
                self._orig_up(k, True)
            return
        self._orig_up(key)

    def _hold(self, key):
        k = self._plain(key)
        if k in KEYS:
            if self.mode == "letter":
                self._orig_hold(k, True)
            return
        self._orig_hold(key)

    def test_text(self):
        if not self.recent:
            return "Key test: press some keys"
        pairs = ", ".join(f"{t} (position code: {r})" if r != t else t for r, t in self.recent)
        return f"Key test [{self.mode}]: {pairs}"


# --------------------------------------------------------------------------- keyboard -> gamepad bindings
# (control, name shown in the Keys tab, gamepad field, value while held)
CONTROLS = [
    ("ls_up", "Left stick up", "left_stick_y", -1.0), ("ls_down", "Left stick down", "left_stick_y", 1.0),
    ("ls_left", "Left stick left", "left_stick_x", -1.0), ("ls_right", "Left stick right", "left_stick_x", 1.0),
    ("rs_up", "Right stick up", "right_stick_y", -1.0), ("rs_down", "Right stick down", "right_stick_y", 1.0),
    ("rs_left", "Right stick left", "right_stick_x", -1.0), ("rs_right", "Right stick right", "right_stick_x", 1.0),
    ("lt", "Left trigger (L2)", "left_trigger", 1.0), ("rt", "Right trigger (R2)", "right_trigger", 1.0),
    ("a", "A (cross)", "a", 1), ("b", "B (circle)", "b", 1), ("x", "X (square)", "x", 1), ("y", "Y (triangle)", "y", 1),
    ("lb", "Left bumper (L1)", "left_bumper", 1), ("rb", "Right bumper (R1)", "right_bumper", 1),
    ("dpad_up", "Dpad up", "dpad_up", 1), ("dpad_down", "Dpad down", "dpad_down", 1),
    ("dpad_left", "Dpad left", "dpad_left", 1), ("dpad_right", "Dpad right", "dpad_right", 1),
    ("start", "Start (options)", "start", 1), ("back", "Back (share)", "back", 1),
]
DEFAULT_BINDS = {"ls_up": "w", "ls_down": "s", "ls_left": "a", "ls_right": "d",
                 "rs_up": "up arrow", "rs_down": "down arrow", "rs_left": "left arrow", "rs_right": "right arrow",
                 "lt": "z", "rt": "c", "a": "k", "b": "l", "x": "j", "y": "i", "lb": "q", "rb": "e",
                 "dpad_up": "t", "dpad_down": "g", "dpad_left": "f", "dpad_right": "h",
                 "start": "enter", "back": "backspace"}
# keys the simulator itself uses (binding them to a control does both)
APP_KEYS = {"1": "camera 1", "2": "camera 2", "3": "camera 3", "4": "camera 4", "5": "camera 5", "p": "pause",
            "tab": "hide panels", "f1": "help", "n": "enter NECTAR", "f2": "keyboard gamepad", "f3": "key reading",
            "f4": "key test", "f5": "reload", "escape": "cancel", "space": "replay play"}


def _binds_file():
    import os
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tuning", "keys.json")


def load_binds():
    import json
    out = dict(DEFAULT_BINDS)
    try:
        with open(_binds_file(), encoding="utf-8") as f:
            data = json.load(f)
        out.update({k: v for k, v in data.get("binds", {}).items() if k in out and isinstance(v, str)})
    except (OSError, ValueError):
        pass
    return out


def load_gamepads_on():
    """False when the Keys tab switched gamepads off (a device that isn't a real gamepad moves the robot)."""
    import json
    try:
        with open(_binds_file(), encoding="utf-8") as f:
            return bool(json.load(f).get("gamepads", True))
    except (OSError, ValueError):
        return True


def save_binds(binds, gamepads=None):
    import json
    import os
    p = _binds_file()
    if gamepads is None:
        gamepads = load_gamepads_on()
    reader = load_reader()
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump({"note": "Keyboard keys for the gamepad controls (Keys tab). Key names are what this computer "
                           "sends for the key.", "binds": binds, "gamepads": bool(gamepads), "reader": reader,
                   "controllers": _load_slots()}, f, indent=2, ensure_ascii=False)


def gamepad_info():
    """[(name, {left x, left y, right x, right y})] of the gamepads Panda3D found."""
    from ursina import held_keys, input_handler
    out = []
    for i, dev in enumerate(getattr(input_handler, "gamepads", []) or []):
        prefix = "gamepad" if i == 0 else f"gamepad_{i}"
        vals = {k: held_keys[f"{prefix} {k}"] for k in ("left stick x", "left stick y", "right stick x", "right stick y")}
        out.append((getattr(dev, "name", str(dev)) or "gamepad", vals))
    return out


def key_label(name):
    if not name:
        return "(none)"
    return {"up arrow": "Up", "down arrow": "Down", "left arrow": "Left", "right arrow": "Right",
            "enter": "Enter", "backspace": "Backspace", "space": "Space", "left shift": "L Shift",
            "right shift": "R Shift", "left control": "L Ctrl", "right control": "R Ctrl",
            "<": "less", ">": "greater"}.get(name, name.upper()
                                                                                                if len(name) == 1 else name)


# --------------------------------------------------------------------------- "System direct" keyboard reader
# Reads which keys are held straight from the operating system, every frame, instead of from the 3D window's key
# events. No extra library. Linux: the keyboard devices in /dev/input (works under Wayland / Hyprland, needs the
# user in the "input" group). Windows: GetAsyncKeyState. Keys count only while the simulator window is in front.
_LINUX_CODES = {1: "escape", 14: "backspace", 15: "tab", 28: "enter", 57: "space", 42: "left shift",
                54: "right shift", 29: "left control", 97: "right control", 103: "up arrow", 105: "left arrow",
                106: "right arrow", 108: "down arrow", 11: "0"}
_LINUX_CODES.update({2 + i: str(i + 1) for i in range(9)})
for _code, _row in ((16, "qwertyuiop"), (30, "asdfghjkl"), (44, "zxcvbnm")):
    _LINUX_CODES.update({_code + i: ch for i, ch in enumerate(_row)})
_LINUX_CODES.update({59 + i: f"f{i + 1}" for i in range(10)})
_LINUX_CODES.update({87: "f11", 88: "f12"})

_WIN_VK = {"escape": 0x1B, "backspace": 0x08, "tab": 0x09, "enter": 0x0D, "space": 0x20, "left shift": 0xA0,
           "right shift": 0xA1, "left control": 0xA2, "right control": 0xA3, "up arrow": 0x26, "left arrow": 0x25,
           "right arrow": 0x27, "down arrow": 0x28}
_WIN_VK.update({ch: ord(ch.upper()) for ch in "abcdefghijklmnopqrstuvwxyz0123456789"})
_WIN_VK.update({f"f{i}": 0x6F + i for i in range(1, 13)})

DIRECT_NAMES = sorted(set(_LINUX_CODES.values()) | set(_WIN_VK))


class DirectKeys:
    """Held keys read from the operating system. start() returns None, or a message why it can't work here."""

    def __init__(self):
        self.ok = False
        self.held = set()
        self._codes = set()
        self._files = []
        self._thread = None
        self._stop = False
        self.name = ""

    def start(self):
        import sys
        if sys.platform.startswith("win"):
            import ctypes
            self._gaks = ctypes.windll.user32.GetAsyncKeyState
            self.ok, self.name = True, "Windows (GetAsyncKeyState)"
            return None
        if sys.platform.startswith("linux"):
            return self._start_linux()
        return "System direct works on Linux and Windows only."

    def _start_linux(self):
        import os
        import re
        import threading
        try:
            with open("/proc/bus/input/devices", encoding="utf-8", errors="replace") as f:
                blocks = f.read().split("\n\n")
        except OSError as e:
            return f"Can't list the input devices ({e})."
        events, names = [], []
        for b in blocks:
            h = re.search(r"^H: Handlers=(.*)$", b, re.M)
            ev = re.search(r"^B: EV=([0-9a-fA-F]+)", b, re.M)
            if not h or not ev or "kbd" not in h.group(1) or not (int(ev.group(1), 16) & 0x2):
                continue
            keys = re.search(r"^B: KEY=([0-9a-fA-F ]+)$", b, re.M)
            if keys and len(keys.group(1).split()) < 3:       # power buttons, lid switch ...: not a keyboard
                continue
            m = re.search(r"\bevent(\d+)\b", h.group(1))
            n = re.search(r'^N: Name="(.*)"$', b, re.M)
            if m:
                events.append(f"/dev/input/event{m.group(1)}")
                names.append(n.group(1) if n else events[-1])
        if not events:
            return "No keyboard found in /dev/input."
        denied = []
        for p in events:
            try:
                self._files.append(os.open(p, os.O_RDONLY | os.O_NONBLOCK))
            except PermissionError:
                denied.append(p)
            except OSError:
                pass
        if not self._files:
            return ("No permission to read the keyboard (" + ", ".join(denied[:2]) + "). Run "
                    "'sudo usermod -aG input $USER', log out and in again, then pick System direct again.")
        self.ok, self.name = True, "Linux /dev/input: " + ", ".join(names[:2])
        self._thread = threading.Thread(target=self._read_linux, daemon=True, name="keyboard-direct")
        self._thread.start()
        return None

    def _read_linux(self):
        import os
        import select
        import struct
        fmt = "llHHi"                                   # struct input_event: time, type, code, value
        size = struct.calcsize(fmt)
        while not self._stop:
            try:
                r, _, _ = select.select(self._files, [], [], 0.2)
            except (OSError, ValueError):
                return
            for fd in r:
                try:
                    data = os.read(fd, size * 64)
                except BlockingIOError:
                    continue
                except OSError:
                    continue
                for i in range(0, len(data) - size + 1, size):
                    _s, _us, typ, code, val = struct.unpack_from(fmt, data, i)
                    if typ == 1:                         # EV_KEY: 1 down, 2 repeat, 0 up
                        if val:
                            self._codes.add(code)
                        else:
                            self._codes.discard(code)

    def poll(self):
        """The key names held right now."""
        if not self.ok:
            return set()
        if self._files:
            return {_LINUX_CODES[c] for c in list(self._codes) if c in _LINUX_CODES}
        g = self._gaks
        return {n for n, vk in _WIN_VK.items() if g(vk) & 0x8000}

    def stop(self):
        self._stop = True
        import os
        for fd in self._files:
            try:
                os.close(fd)
            except OSError:
                pass
        self._files = []
        self.ok = False


READERS = ["Panda3D by position", "Panda3D by letter", "System direct"]


def load_reader():
    import json
    try:
        with open(_binds_file(), encoding="utf-8") as f:
            v = json.load(f).get("reader")
        return v if v in READERS else READERS[0]
    except (OSError, ValueError):
        return READERS[0]


def save_reader(v):
    import json
    import os
    p = _binds_file()
    data = {}
    try:
        with open(p, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        data = {"binds": dict(DEFAULT_BINDS)}
    data["reader"] = v
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


# --------------------------------------------------------------------------- USB controllers
def _load_slots():
    import json
    try:
        with open(_binds_file(), encoding="utf-8") as f:
            d = json.load(f).get("controllers", {})
        return {k: int(v) for k, v in d.items() if int(v) in (0, 1, 2)}
    except (OSError, ValueError, TypeError, AttributeError):
        return {}


def _save_slots(slots):
    import json
    import os
    p = _binds_file()
    data = {}
    try:
        with open(p, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        data = {"binds": dict(DEFAULT_BINDS)}
    known = data.get("controllers", {}) if isinstance(data.get("controllers"), dict) else {}
    known.update(slots)
    data["controllers"] = known
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


class Controllers:
    """The USB controllers (gamepads) and which FTC gamepad each one is.

    Ursina reads the controller list once at start-up; here it is read again whenever a controller is plugged in
    or out. Controller i sends its values as held_keys["gamepad ..."] (i = 0) or held_keys["gamepad_<i> ..."].
    Each one is FTC gamepad 1, gamepad 2 or not used: chosen in the Keys tab, or like on the Driver Station by
    holding Start + A (gamepad 1) or Start + B (gamepad 2) on it. A new controller becomes gamepad 1, then 2.
    The choice is remembered per controller name (tuning/keys.json)."""

    def __init__(self, on_note=None):
        import builtins
        self.base = builtins.base
        self.on_note = on_note or (lambda t: None)
        self.slots = []                     # FTC gamepad number (1, 2, or 0 = not used) per controller
        self.rested = set()
        self.names = []
        self.base.accept("connect-device", self._changed, [True])
        self.base.accept("disconnect-device", self._changed, [False])
        self.refresh(note=False)

    @staticmethod
    def real_gamepad(dev):
        """False for devices that only look like a gamepad: on Linux a PS4-style controller (like the REV USB
        gamepad) also shows up as its motion sensor (it reads gravity: the robot would drive by itself) and its
        touchpad."""
        name = (getattr(dev, "name", "") or "").lower()
        if any(w in name for w in ("motion sensor", "touchpad", "accelerometer", "gyro")):
            return False
        try:                       # which buttons it HAS (their state can be unknown until the first press)
            names = {str(b.handle) for b in dev.buttons}
        except Exception:
            return True
        return not names or bool(names & {"face_a", "face_b", "face_x", "face_y", "face_1", "face_2"})

    @staticmethod
    def prefix(i):
        return "gamepad" if i == 0 else f"gamepad_{i}"

    def refresh(self, note=True):
        from panda3d.core import InputDevice
        from ursina import held_keys, input_handler
        try:
            from ursina import gamepad as ug
        except Exception:
            return
        devs = [d for d in self.base.devices.getDevices(InputDevice.DeviceClass.gamepad) if self.real_gamepad(d)]
        old = dict(_load_slots())
        old.update(dict(zip(self.names, self.slots)))
        for k in [k for k in list(held_keys.keys()) if k.startswith("gamepad")]:
            held_keys[k] = 0
        input_handler.gamepads = devs
        ug.connect_all()
        self.rested = set()                  # (controller, axis) seen at rest: only those count
        self.names = [getattr(d, "name", "") or f"controller {i + 1}" for i, d in enumerate(devs)]
        slots, used = [], set()
        for n in self.names:                 # a remembered choice; a new controller fills gamepad 1, then 2
            s = old.get(n)
            if s is None or (s and s in used):
                s = next((g for g in (1, 2) if g not in used), 0)
            slots.append(s)
            if s:
                used.add(s)
        self.slots = slots
        if note:
            self.on_note("Controllers: " + ("; ".join(f"{n} = gamepad {s}" if s else f"{n} = not used"
                                                       for n, s in zip(self.names, self.slots)) or "none")
                         + ". Start + A / Start + B on a controller, or the Keys tab, changes it.")

    def _changed(self, connected, *args):
        self.refresh()

    def set_slot(self, i, g):
        """Controller i becomes FTC gamepad g (another controller that was g is swapped)."""
        if i >= len(self.slots):
            return
        old = self.slots[i]
        for j, s in enumerate(self.slots):
            if j != i and s == g and g:
                self.slots[j] = old
        self.slots[i] = g
        _save_slots(dict(zip(self.names, self.slots)))

    def axis(self, i, name):
        """Controller i's axis value, but 0 until the axis has been seen at rest (near 0) once: a stick that
        reads -1 (or gravity) without anyone touching it never rests, so it can't drive the robot."""
        from ursina import held_keys
        v = held_keys[f"{self.prefix(i)} {name}"]
        key = (i, name)
        if key not in self.rested:
            if abs(v) < 0.2:
                self.rested.add(key)
            else:
                return 0.0
        return v

    def index_for(self, g):
        """Controller index that is FTC gamepad g, or None."""
        for i, s in enumerate(self.slots):
            if s == g:
                return i
        return None

    def check_start_combo(self):
        """Start + A / Start + B held on a controller: make it gamepad 1 / 2 (like the Driver Station)."""
        from ursina import held_keys
        for i in range(len(self.slots)):
            p = self.prefix(i)
            if held_keys[f"{p} start"]:
                for btn, g in (("a", 1), ("b", 2)):
                    if held_keys[f"{p} {btn}"] and self.slots[i] != g:
                        self.set_slot(i, g)
                        self.on_note(f"{self.names[i]} is now gamepad {g} (Start + {btn.upper()})")
