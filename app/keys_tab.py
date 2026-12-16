"""Keys tab (right side): which keyboard key stands in for each gamepad control.

Click a control, then press the key you want. The tab stores the key exactly as this computer sends it, so it
works even where the letters come through mixed up (see app/keys.py). Saved in tuning/keys.json."""
from ursina import color, window

from . import keys as K
from .widgets import BTN, BTN_GO, BTN_ON, BTN_STOP, UI_ASPECT, Cycle, Group, button, label, panel

GREY = color.rgb(0.6, 0.62, 0.66)


class KeysTab:
    def __init__(self, app):
        self.app = app
        self.group = Group()
        self.visible = False
        self.capturing = None              # control waiting for a key press

    def show(self, v):
        self.visible = v
        if not v:
            self.capturing = None
        self.build()

    def build(self):
        self.group.clear()
        if not self.visible:
            return
        app = self.app
        g = self.group
        XR = UI_ASPECT / 2 - 0.36
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        label(g, "KEYS", x, y, 0.95, color.rgb(1, 0.85, 0.3))
        button(g, "Defaults", x + 0.235, y + 0.004, 0.085, 0.026, on_click=self.defaults, text_size=0.6)
        y -= 0.035
        label(g, f"Keyboard = gamepad {app.keys_target} (F2 changes it).\n"
                 "Click a control, then press its new key.", x, y, 0.5, GREY)
        y -= 0.045
        binds = app.key_binds
        used = {}
        for k, v in binds.items():
            used.setdefault(v, []).append(k)
        half = (len(K.CONTROLS) + 1) // 2
        for i, (ctl, name, _f, _v) in enumerate(K.CONTROLS):
            col, row = divmod(i, half)
            cx, cy = x + col * 0.163, y - row * 0.03
            label(g, name, cx, cy - 0.005, 0.47)
            key = binds.get(ctl, "")
            if self.capturing == ctl:
                txt, c = "press...", BTN_GO
            else:
                clash = len(used.get(key, [])) > 1 or key in K.APP_KEYS
                txt, c = K.key_label(key), (color.rgb(0.55, 0.38, 0.1) if clash else BTN)
            button(g, txt, cx + 0.1, cy, 0.058, 0.026, on_click=lambda c_=ctl: self.capture(c_), col=c,
                   text_size=0.5)
        y -= half * 0.03 + 0.01
        notes = []
        dup = [K.key_label(k) for k, v in used.items() if len(v) > 1 and k]
        if dup:
            notes.append("Used twice: " + ", ".join(dup))
        app_used = [f"{K.key_label(k)} ({K.APP_KEYS[k]})" for k in used if k in K.APP_KEYS]
        if app_used:
            notes.append("Also a simulator key: " + ", ".join(app_used))
        label(g, "\n".join(notes) or "Orange = a key used twice, or also a simulator key.", x, y, 0.47,
              color.rgb(1, 0.75, 0.4) if notes else GREY)
        y -= 0.05
        Cycle(g, x, y, 0.32, K.READERS, app.reader_choice, self.set_reader, h=0.03, prefix="Keyboard reader: ")
        y -= 0.035
        info = {"Panda3D by position": "keys by their place on the keyboard (works with Hebrew on)",
                "Panda3D by letter": "the letter each key types (for PCs that mix up keys;\nkeep English on)",
                "System direct": "straight from " + (app.direct_keys.name if app.direct_keys else "the system")
                                 + "\n(no lost or stuck keys; Linux: user in the 'input' group)"}
        label(g, info.get(app.reader_choice, ""), x, y, 0.45, GREY)
        y -= 0.045
        button(g, "Key test (F4)", x, y, 0.15, 0.028, on_click=self.key_test, text_size=0.55,
               col=BTN_ON if getattr(app, "key_test", False) else BTN)
        if self.capturing:
            button(g, "Cancel (Esc)", x + 0.17, y, 0.15, 0.028, on_click=self.cancel, text_size=0.55, col=BTN_STOP)
        y -= 0.035
        self.held_text = label(g, "", x, y, 0.5, color.rgb(0.6, 0.9, 1))
        y -= 0.045
        on = app.use_gamepads
        button(g, f"Gamepads: {'on' if on else 'off (keyboard only)'}", x, y, 0.32, 0.028,
               on_click=self.toggle_gamepads, text_size=0.55, col=BTN if on else BTN_STOP)
        y -= 0.033
        ctl = getattr(app, "controllers", None)
        for i, name in enumerate((ctl.names if ctl else [])[:3]):
            opts = ["gamepad 1", "gamepad 2", "not used"]
            cur = f"gamepad {ctl.slots[i]}" if ctl.slots[i] else "not used"
            Cycle(g, x, y, 0.32, opts, cur, lambda v, i=i: self.set_slot(i, v), h=0.026,
                  prefix=f"{name[:22]} = ")
            y -= 0.03
        self.pad_text = label(g, "", x, y, 0.45, GREY)
        self.tick()

    def tick(self):
        """Shows which gamepad controls the keyboard is pressing right now (called 10x a second)."""
        if not self.visible or getattr(self, "held_text", None) is None:
            return
        from ursina import held_keys
        on = [name for ctl, name, _f, _v in K.CONTROLS if held_keys[self.app.key_binds.get(ctl, "")]]
        try:
            self.held_text.text = ("Pressed now: " + ", ".join(on)) if on else "Pressed now: nothing"
            pads = K.gamepad_info()
            if not pads:
                self.pad_text.text = "No controller found (plug it in: it shows up here)."
            else:
                lines = []
                for i, (name, v) in enumerate(pads[:3]):
                    moving = any(abs(a) > 0.1 for a in v.values())
                    lines.append(f"{i + 1}: {name[:26]}  L {v['left stick x']:+.1f} {v['left stick y']:+.1f}"
                                 f"  R {v['right stick x']:+.1f} {v['right stick y']:+.1f}"
                                 + ("  MOVING" if moving and self.app.use_gamepads else ""))
                lines.append("Start + A / Start + B on a controller makes it gamepad 1 / 2.")
                self.pad_text.text = "\n".join(lines)
        except Exception:
            pass

    # ------------------------------------------------------------------ actions
    def capture(self, ctl):
        self.capturing = ctl
        d = self.app.direct_keys
        if d is not None:                       # System direct: only a key pressed from now on counts
            self.app._direct_prev = set(d.poll())
        self.app.status("Press the key for " + dict((c, n) for c, n, _f, _v in K.CONTROLS)[ctl] + " (Esc cancels)")
        self.build()

    def cancel(self):
        self.capturing = None
        self.build()

    def on_key(self, key):
        """A key press while capturing: bind it. Returns True when the key was used here."""
        if not self.capturing:
            return False
        if key.endswith(" up") or key.endswith(" hold") or "mouse" in key or key.startswith("scroll") \
                or key.startswith("gamepad"):
            return key.endswith(" up") or key.endswith(" hold")
        if key == "escape":
            self.cancel()
            return True
        ctl = self.capturing
        self.capturing = None
        self.app.key_binds[ctl] = key
        K.save_binds(self.app.key_binds, gamepads=self.app.use_gamepads)
        name = dict((c, n) for c, n, _f, _v in K.CONTROLS)[ctl]
        self.app.status(f"{name} = {K.key_label(key)} (saved)")
        self.build()
        return True

    def defaults(self):
        self.app.key_binds = dict(K.DEFAULT_BINDS)
        K.save_binds(self.app.key_binds, gamepads=self.app.use_gamepads)
        self.app.status("Keys back to the defaults (W/A/S/D, arrows, K/L/J/I ...)")
        self.build()

    def set_reader(self, v):
        self.app.set_reader(v)
        self.build()

    def set_slot(self, i, v):
        ctl = self.app.controllers
        ctl.set_slot(i, {"gamepad 1": 1, "gamepad 2": 2}.get(v, 0))
        self.app.status(f"{ctl.names[i]} = {v}")
        self.build()

    def toggle_gamepads(self):
        self.app.use_gamepads = not self.app.use_gamepads
        K.save_binds(self.app.key_binds, gamepads=self.app.use_gamepads)
        self.app.status("Gamepads " + ("on" if self.app.use_gamepads else "off: only the keyboard drives the robot"))
        self.build()

    def key_test(self):
        self.app.key_test = not getattr(self.app, "key_test", False)
        self.app.status("Key test on: the bottom line shows what each key press sends" if self.app.key_test
                        else "Key test off")
        self.build()
