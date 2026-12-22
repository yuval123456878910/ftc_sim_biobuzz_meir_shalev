"""Windows for plugins (app/plugins.py): draggable, closable, filled from top to bottom with ready-made rows."""
import math

from ursina import Entity, Mesh, Texture, Vec3, color, destroy, mouse
from ursina.shaders import unlit_shader

from .widgets import BTN, BTN_ON, BTN_STOP, UI_ASPECT, Group, button, label, panel, text_input, ui_root

TITLE_H = 0.034
PAD = 0.012
NAMED = {"white": (1, 1, 1), "red": (1, 0.35, 0.35), "green": (0.4, 1, 0.5), "blue": (0.45, 0.65, 1), "yellow": (1, 0.85, 0.3),
         "orange": (1, 0.6, 0.2), "purple": (0.8, 0.5, 1), "cyan": (0.3, 0.9, 1), "pink": (1, 0.55, 0.85),
         "gray": (0.65, 0.68, 0.72), "black": (0, 0, 0)}


def to_color(c, default="white"):
    """A color name, (r, g, b) or (r, g, b, a) with values 0..1 -> an Ursina color."""
    if c is None:
        c = default
    if isinstance(c, str):
        if c not in NAMED:
            raise ValueError(f"unknown color '{c}'. Use one of: {', '.join(NAMED)}, or (r, g, b) with values 0 to 1")
        c = NAMED[c]
    c = tuple(float(v) for v in c)
    return color.rgba(*(c if len(c) == 4 else c[:3] + (1.0,)))


def _show(t, txt):
    if getattr(t, "raw_text", None) != txt:
        t.text = txt


class Window:
    """Made with sim.window(title). Every row method adds one row under the last one."""

    def __init__(self, plugin, title, width, x, y):
        self._p, self.title, self.width = plugin, title, max(0.2, min(1.2, float(width)))
        self._g = Group()
        self._ticks = []                    # functions run 10 times a second while the window is open
        self.x, self.y, self._z = x, y, 0.0
        self.is_open, self._shown = True, True
        self._h = TITLE_H + PAD
        self._bg = panel(self._g, x, y, self.width, self._h)
        self._bg.color = color.rgba(0.06, 0.07, 0.1, 0.94)
        self._bar = button(self._g, title, x, y, self.width - 0.034, TITLE_H, col=color.rgba(0.14, 0.2, 0.3, 1), text_size=0.72)
        self._bar.highlight_color = self._bar.pressed_color = self._bar.color
        self._bar.text_entity.origin = (-0.5, 0)
        self._bar.text_entity.x = -0.5 + 0.012 / (self.width - 0.034)
        button(self._g, "x", x + self.width - 0.034, y, 0.034, TITLE_H, on_click=self.close, col=BTN_STOP, text_size=0.8)
        self._cy = y - TITLE_H - PAD
        self._drag = None

    # ---------------------------------------------------------------- open / close / move
    def open(self):
        self.is_open = True
        self._p.manager.window_changed(self)

    def close(self):
        self.is_open = False
        self._p.manager.window_changed(self)

    def toggle(self):
        self.close() if self.is_open else self.open()

    def _set_shown(self, v):
        if v != self._shown:
            self._shown = v
            self._g.show(v)

    def _move(self, dx, dy, dz=0.0):
        for e in self._g.items:
            if e.parent == ui_root():       # not the tooltips: they follow the mouse
                e.x, e.y, e.z = e.x + dx, e.y + dy, e.z + dz
        self.x, self.y, self._cy, self._z = self.x + dx, self.y + dy, self._cy + dy, self._z + dz

    def _to(self, x, y):
        """Move the top left corner there, keeping the title bar on the screen."""
        x = max(-UI_ASPECT / 2, min(UI_ASPECT / 2 - self.width, x))
        y = max(-0.45, min(0.455, y))
        self._move(x - self.x, y - self.y)

    def _press(self):
        e = mouse.hovered_entity
        if e is None or e not in self._g.items:
            return False
        if e is self._bar:
            s = ui_root().scale_x
            self._drag = (self.x - mouse.x / s, self.y - mouse.y / s)
        return True

    def _drag_tick(self):
        """True when a drag just ended."""
        if self._drag is None:
            return False
        if not mouse.left:
            self._drag = None
            return True
        s = ui_root().scale_x
        self._to(self._drag[0] + mouse.x / s, self._drag[1] + mouse.y / s)
        return False

    def _tick(self):
        for fn in list(self._ticks):
            fn()

    def _destroy(self):
        self._g.clear()
        self._ticks = []

    # ---------------------------------------------------------------- rows
    def _row(self, h):
        """Reserve a row: returns its (x, y) and the width inside the window."""
        y = self._cy
        self._cy -= h
        self._h += h
        self._bg.scale_y = self._h
        return self.x + PAD, y, self.width - 2 * PAD

    def _placed(self, first):
        """New things go in front of the window's own background, wherever the window is in the stack."""
        for e in self._g.items[first:]:
            if e.parent == ui_root():
                e.z += self._z
                e.enabled = self._shown

    def _call(self, fn):
        return lambda *a: self._p.call(fn, *a)

    def text(self, value, color=None, size=0.68, lines=1):
        """A line of text. `value` is a string, or a function that returns one (asked 10 times a second).
        `lines` = how many lines to leave room for."""
        n = len(self._g.items)
        x, y, _ = self._row(0.026 * size / 0.68 * max(lines, str(value).count("\n") + 1 if isinstance(value, str) else 1) + 0.004)
        t = label(self._g, "" if callable(value) else str(value), x, y, size, to_color(color))
        if callable(value):
            self._ticks.append(lambda: _show(t, str(value())))
        self._placed(n)
        return t

    def heading(self, text):
        return self.text(text, color="yellow", size=0.78)

    def space(self, h=0.012):
        self._row(h)

    def button(self, text, on_click, tip=None, color=None):
        return self.buttons([(text, on_click)], tip=tip, color=color)[0]

    def buttons(self, items, tip=None, color=None):
        """Buttons next to each other: [("Text", function), ...]."""
        n = len(self._g.items)
        x, y, w = self._row(0.038)
        bw = (w - 0.008 * (len(items) - 1)) / len(items)
        out = [button(self._g, t, x + i * (bw + 0.008), y, bw, on_click=self._call(fn), text_size=0.66, tooltip=tip,
                      col=to_color(color) if color else BTN) for i, (t, fn) in enumerate(items)]
        self._placed(n)
        return out

    def toggle_button(self, text, value, on_change):
        """An on / off button. on_change(True or False)."""
        n = len(self._g.items)
        x, y, w = self._row(0.038)
        st = {"v": bool(value)}
        b = button(self._g, "", x, y, w, text_size=0.66)

        def paint():
            b.text = f"{text}: {'on' if st['v'] else 'off'}"
            b.color = BTN_ON if st["v"] else BTN

        def click():
            st["v"] = not st["v"]
            paint()
            self._p.call(on_change, st["v"])
        b.on_click = click
        paint()
        self._placed(n)
        return b

    def choice(self, text, options, value, on_change):
        """A button that goes through a list. on_change(option)."""
        options = list(options)
        n = len(self._g.items)
        x, y, w = self._row(0.038)
        st = {"i": options.index(value) if value in options else 0}
        b = button(self._g, "", x, y, w, text_size=0.66)

        def paint():
            b.text = f"{text}: {options[st['i']] if options else '(none)'}"

        def click():
            if options:
                st["i"] = (st["i"] + 1) % len(options)
                paint()
                self._p.call(on_change, options[st["i"]])
        b.on_click = click
        paint()
        self._placed(n)
        return b

    def number(self, text, value, on_change, step=1.0, low=None, high=None, decimals=1):
        """A number with - and + buttons (Shift = 4 times faster). on_change(number)."""
        from .widgets import NumberRow
        n = len(self._g.items)
        x, y, w = self._row(0.034)
        st = {"v": float(value)}

        def put(v):
            st["v"] = v
            self._p.call(on_change, v)
        r = NumberRow(self._g, text, x, y, lambda: st["v"], put, step=step, fmt="{:.%df}" % decimals, w=w, lo=low, hi=high)
        self._placed(n)
        return r

    def text_box(self, text, value, on_change):
        """A text the user can change (a click asks for the new one). on_change(text)."""
        n = len(self._g.items)
        x, y, w = self._row(0.036)
        label(self._g, text, x, y - 0.006, 0.66)
        b = text_input(self._g, value, x + w * 0.4, y, w * 0.6, on_change=self._call(on_change), title=text)
        self._placed(n)
        return b

    def image(self, path, height=0.15):
        """A picture file (relative to the plugin's folder)."""
        import os
        from PIL import Image
        p = path if os.path.isabs(path) else os.path.join(self._p.folder, path)
        with Image.open(p) as im:
            tex = Texture(im.convert("RGBA"))
        n = len(self._g.items)
        x, y, w = self._row(height + 0.008)
        iw = min(w, height * tex.width / max(1, tex.height))
        e = self._g.add(Entity(parent=ui_root(), model="quad", texture=tex, origin=(-0.5, 0.5), position=(x, y, 0),
                               scale=(iw, iw * tex.height / max(1, tex.width)), shader=unlit_shader))
        self._placed(n)
        return e

    def graph(self, lines, seconds=10.0, height=0.13, low=None, high=None):
        """A live graph. lines = [("Name", function returning a number, color), ...]. The time is the simulator's clock.
        low / high fix the range; without them it fits the values."""
        lines = [(ln[0], ln[1], ln[2] if len(ln) > 2 else c) for ln, c in zip(lines, ("cyan", "yellow", "green", "pink", "orange",
                                                                                     "purple", "red", "white"))]
        n = len(self._g.items)
        x, y, w = self._row(height + 0.03)
        self._g.add(Entity(parent=ui_root(), model="quad", origin=(-0.5, 0.5), position=(x, y, 0.5), scale=(w, height),
                           color=color.rgba(0, 0, 0, 0.6)))
        plots = []
        for i, (name, _, c) in enumerate(lines):
            m = Mesh(vertices=[Vec3(0, 0, 0), Vec3(0, 0, 0)], mode="line", thickness=2)
            e = self._g.add(Entity(parent=ui_root(), model=m, position=(x, y, 0.2), color=to_color(c), shader=unlit_shader))
            t = label(self._g, name, x + i * w / len(lines), y - height - 0.004, 0.56, to_color(c))
            plots.append((e, t, []))
        top = label(self._g, "", x + 0.004, y - 0.003, 0.5, to_color("gray"))
        bottom = label(self._g, "", x + 0.004, y - height + 0.016, 0.5, to_color("gray"))
        world = self._p.manager.app.world

        def tick():
            now = world.time
            for (name, fn, _), (e, t, pts) in zip(lines, plots):
                v = fn()
                if pts and now < pts[-1][0]:             # the clock was reset
                    pts.clear()
                if v is not None and math.isfinite(v) and (not pts or now > pts[-1][0]):
                    pts.append((now, float(v)))
                while pts and pts[0][0] < now - seconds:
                    pts.pop(0)
                _show(t, f"{name} {pts[-1][1]:.4g}" if pts else name)
            vals = [v for _, _, pts in plots for _, v in pts]
            if not vals:
                return
            lo = min(vals) if low is None else low
            hi = max(vals) if high is None else high
            if hi - lo < 1e-6:
                lo, hi = (lo, lo + 1.0) if low is not None else (hi - 1.0, hi) if high is not None else (lo - 0.5, hi + 0.5)
            _show(top, f"{hi:.4g}")
            _show(bottom, f"{lo:.4g}")
            for e, _, pts in plots:
                vs = [Vec3((a - now + seconds) / seconds * w, (min(hi, max(lo, v)) - hi) / (hi - lo) * height, 0) for a, v in pts]
                if len(vs) > 1 and getattr(e, "_last", None) != (len(vs), vs[0], vs[-1]):
                    e._last = (len(vs), vs[0], vs[-1])
                    e.model.vertices = vs
                    e.model.generate()
        self._ticks.append(tick)
        self._placed(n)

    def clear(self):
        """Remove all rows (to fill the window again)."""
        keep = self._g.items[:3]
        old, self._g.items = self._g.items[3:], keep
        self._p.manager.later(lambda: [destroy(e) for e in old])    # maybe called from one of these buttons
        for e in old:
            e.enabled = False
        self._ticks = []
        self._h = TITLE_H + PAD
        self._bg.scale_y = self._h
        self._cy = self.y - TITLE_H - PAD
