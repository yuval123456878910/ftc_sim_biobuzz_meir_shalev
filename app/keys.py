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
            "tab": "hide panels", "n": "enter NECTAR", "f2": "keyboard gamepad", "f3": "key reading",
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
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump({"note": "Keyboard keys for the gamepad controls (Keys tab). Key names are what this computer "
                           "sends for the key.", "binds": binds, "gamepads": bool(gamepads)}, f, indent=2,
                  ensure_ascii=False)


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
