"""Tiny UI toolkit on top of Ursina buttons/text (all positions in camera.ui units, y up)."""
from ursina import Button, Entity, Text, camera, color, destroy, held_keys, window

BTN = color.rgb(0.2, 0.22, 0.27)
BTN_ON = color.rgb(0.15, 0.45, 0.75)
BTN_GO = color.rgb(0.15, 0.55, 0.25)
BTN_STOP = color.rgb(0.65, 0.18, 0.18)
PANEL = color.rgba(0.05, 0.06, 0.08, 0.78)

# The whole interface is laid out for this screen shape (the window opens at 1600 x 900): x runs from
# -UI_ASPECT / 2 to +UI_ASPECT / 2, y from -0.5 to 0.5. fit_ui() scales it to the window, so buttons, text
# and panels grow and shrink together and never overlap or leave the window.
UI_ASPECT = 16 / 9
_root = None


def ui_root():
    """Parent of every simulator button, label and panel (instead of camera.ui)."""
    global _root
    if _root is None:
        _root = Entity(parent=camera.ui, name="sim_ui", eternal=True)
    return _root


def fit_ui():
    """Scale the interface to fit the window (call every frame; does nothing when the window kept its shape)."""
    r = ui_root()
    s = min(1.0, window.aspect_ratio / UI_ASPECT)   # wider than 16:9: full height; narrower: full width
    if r.scale_x != s:
        r.scale = (s, s, 1)
    r.x = r.y = 0     # Ursina shifts the x of the things on camera.ui when the window changes shape


class Group:
    """A set of UI entities that are shown / hidden / destroyed together."""

    def __init__(self):
        self.items = []

    def add(self, e):
        self.items.append(e)
        return e

    def show(self, v=True):
        for e in self.items:
            e.enabled = v

    def clear(self):
        for e in self.items:
            destroy(e)
        self.items = []


def panel(group, x, y, w, h):
    """Dark background rectangle, top-left at (x, y). Absorbs clicks."""
    return group.add(Entity(parent=ui_root(), model="quad", origin=(-0.5, 0.5), position=(x, y, 1), scale=(w, h),
                            color=PANEL, collider="box"))


def button(group, text, x, y, w=0.11, h=0.032, on_click=None, col=BTN, text_size=0.72, tooltip=None):
    """Button by its top-left corner."""
    b = Button(text=text, parent=ui_root(), position=(x + w / 2, y - h / 2, 0), scale=(w, h), color=col,
               text_size=text_size, radius=0.15)
    if on_click:
        b.on_click = on_click
    return group.add(b)


def label(group, text, x, y, size=0.75, col=color.white, **kw):
    return group.add(Text(text=text, parent=ui_root(), position=(x, y, 0), origin=(-0.5, 0.5), scale=size,
                          color=col, **kw))


def text_input(group, value, x, y, w=0.2, on_change=None, title="Edit"):
    """Shows a value; clicking it opens a small prompt to type a new one."""
    from . import dialogs
    b = button(group, str(value) or "(click to set)", x, y, w, 0.03, col=color.rgb(0.1, 0.11, 0.14), text_size=0.7)

    def edit():
        v = dialogs.ask_string(title, b.text if b.text != "(click to set)" else "")
        if v is not None:
            b.text = v or "(click to set)"
            if on_change:
                on_change(v)
    b.on_click = edit
    return b


def step_mult():
    return 4.0 if held_keys["shift"] else 1.0


class NumberRow:
    """caption   value   [-] [+]"""

    def __init__(self, group, caption, x, y, get, set_, step=1.0, fmt="{:.2f}", w=0.36, lo=None, hi=None):
        self.get, self.set_, self.step, self.fmt, self.lo, self.hi = get, set_, step, fmt, lo, hi
        label(group, caption, x, y - 0.004, 0.7)
        self.value_text = label(group, "", x + w * 0.5, y - 0.004, 0.7, color.rgb(0.6, 0.9, 1))
        button(group, "-", x + w - 0.075, y, 0.034, 0.026, lambda: self.bump(-1), text_size=0.9)
        button(group, "+", x + w - 0.036, y, 0.034, 0.026, lambda: self.bump(+1), text_size=0.9)
        self.refresh()

    def bump(self, sgn):
        v = float(self.get()) + sgn * self.step * step_mult()
        if self.lo is not None:
            v = max(self.lo, v)
        if self.hi is not None:
            v = min(self.hi, v)
        self.set_(round(v, 4))
        self.refresh()

    def refresh(self):
        try:
            self.value_text.text = self.fmt.format(self.get())
        except Exception:
            self.value_text.text = str(self.get())


class Cycle:
    """Button that cycles through options and shows the current one."""

    def __init__(self, group, x, y, w, options, current, on_change, h=0.032, prefix=""):
        self.options = list(options)
        self.prefix = prefix
        self.idx = self.options.index(current) if current in self.options else 0
        self.on_change = on_change
        self.btn = button(group, "", x, y, w, h, self.next)
        self.refresh()

    def next(self):
        if not self.options:
            return
        self.idx = (self.idx + 1) % len(self.options)
        self.refresh()
        self.on_change(self.value)

    @property
    def value(self):
        return self.options[self.idx] if self.options else None

    def set_options(self, options, current=None):
        self.options = list(options)
        if current in self.options:
            self.idx = self.options.index(current)
        else:
            self.idx = 0
        self.refresh()

    def refresh(self):
        v = self.value if self.options else "(none)"
        self.btn.text = f"{self.prefix}{v}"
