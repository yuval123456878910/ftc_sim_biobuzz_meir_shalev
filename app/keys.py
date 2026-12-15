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
