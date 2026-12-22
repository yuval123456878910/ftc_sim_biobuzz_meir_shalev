"""Tiny UI toolkit on top of Ursina buttons/text (all positions in camera.ui units, y up)."""
from ursina import Button, Entity, Text, camera, color, destroy, held_keys, window
from ursina.prefabs.tooltip import Tooltip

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
            if isinstance(e, Tooltip):
                if not v:
                    e.enabled = False     # a tip only shows while the mouse is on its button
                continue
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
    if tooltip:
        set_tooltip(group, b, tooltip)
    return group.add(b)


def set_tooltip(group, b, text):
    """Plain-words explanation, shown while the mouse is over the button AND Ctrl is held (tick_tooltips)."""
    old = getattr(b, "ctrl_tip", None)
    if old is not None:
        old.text = text
        return
    tip = Tooltip(text, wordwrap=46, scale=0.75)
    b.ctrl_tip = tip          # not b.tooltip: Ursina would show that one on every hover
    group.add(tip)            # destroyed with the button


_shown_tip = [None]


def tick_tooltips():
    """Every frame: show the explanation of the control under the mouse while Ctrl is held."""
    from ursina import mouse
    ctrl = held_keys["control"] or held_keys["left control"] or held_keys["right control"]
    e = mouse.hovered_entity
    want = getattr(e, "ctrl_tip", None) if (ctrl and e is not None and e.enabled) else None
    if want is not None and (e.is_empty() or want.is_empty()):
        want = None               # a closed menu / rebuilt panel: the mouse still reports the deleted button for a moment
    cur = _shown_tip[0]
    if cur is want:
        return
    try:
        if cur is not None:
            cur.enabled = False
    except Exception:          # its button was destroyed
        pass
    if want is not None:
        want.enabled = True
    _shown_tip[0] = want


class Stub:
    """Stands in for a button that moved into a menu: old code may still set its .text / .color."""

    def __init__(self, text=""):
        self.text = text
        self.color = None


class Choice:
    """A value picked from a list (what a Cycle button did, now chosen in a menu)."""

    def __init__(self, options, current, on_change):
        self.options = list(options)
        self.idx = self.options.index(current) if current in self.options else 0
        self.on_change = on_change

    @property
    def value(self):
        return self.options[self.idx] if self.options else None

    def set_options(self, options, current=None):
        self.options = list(options)
        self.idx = self.options.index(current) if current in self.options else 0

    def pick(self, v):
        self.set_options(self.options, v)
        self.on_change(v)

    def next(self):
        if self.options:
            self.pick(self.options[(self.idx + 1) % len(self.options)])


class MenuBar:
    """Menu bar like in a desktop program: a row of titles at the top; clicking one opens its list.

    menus: [(title, entries)], entries() gives the list when the menu opens (so check marks are current):
      None = a separator line, or dict(text=, action=, check=None/True/False, key="F5", tip="", enabled=True).
    """
    H = 0.032
    ROW = 0.031

    def __init__(self, group, x, y, menus, width):
        self.menus = menus
        self.y = y
        self.open_i = None
        self.drop = Group()
        self.titles = []
        bar = panel(group, x - 0.01, y + 0.005, width + 0.02, self.H + 0.008)
        bar.color = color.rgba(0.1, 0.11, 0.14, 0.97)
        for i, (title, _) in enumerate(menus):
            w = 0.024 + 0.0105 * len(title)
            b = button(group, title, x, y, w, self.H, on_click=lambda i=i: self.toggle(i),
                       col=color.rgba(0, 0, 0, 0), text_size=0.7)
            b.highlight_color = color.rgba(1, 1, 1, 0.12)
            self.titles.append(b)
            x += w + 0.004
        self.end_x = x

    @property
    def is_open(self):
        return self.open_i is not None

    def owns(self, e):
        """Is this entity part of the menu bar or its open list?"""
        return e is not None and (e in self.titles or e in self.drop.items)

    def toggle(self, i):
        if self.open_i == i:
            self.close()
        else:
            self.open(i)

    def close(self):
        self.drop.clear()
        if self.open_i is not None:
            self.titles[self.open_i].color = color.rgba(0, 0, 0, 0)
        self.open_i = None

    def open(self, i):
        self.close()
        self.open_i = i
        t = self.titles[i]
        t.color = BTN_ON
        entries = self.menus[i][1]()
        w = 0.33
        x0 = t.x - t.scale_x / 2
        y = self.y - self.H - 0.004
        rows = sum(self.ROW if e else 0.012 for e in entries)
        bg = panel(self.drop, x0, y, w, rows + 0.012)
        bg.color = color.rgba(0.08, 0.09, 0.12, 0.98)
        y -= 0.006
        for e in entries:
            if e is None:
                line = Entity(parent=ui_root(), model="quad", origin=(-0.5, 0.5), position=(x0 + 0.01, y - 0.005, 0),
                              scale=(w - 0.02, 0.0015), color=color.rgba(1, 1, 1, 0.18))
                self.drop.add(line)
                y -= 0.012
                continue
            on = e.get("enabled", True)
            mark = {True: "[x] ", False: "[  ] "}.get(e.get("check"), "")
            b = button(self.drop, "", x0 + 0.004, y, w - 0.008, self.ROW - 0.002,
                       on_click=(lambda a=e["action"]: self._run(a)) if on else None,
                       col=color.rgba(0, 0, 0, 0), text_size=0.66, tooltip=e.get("tip"))
            b.highlight_color = BTN_ON if on else color.rgba(0, 0, 0, 0)
            b.text = mark + e["text"]
            b.text_entity.origin = (-0.5, 0)
            b.text_entity.x = -0.47
            if not on:
                b.text_entity.color = color.rgb(0.5, 0.52, 0.56)
            if e.get("key"):
                label(self.drop, e["key"], x0 + w - 0.012, y - 0.007, 0.6, color.rgb(0.6, 0.65, 0.72),
                      ).origin = (0.5, 0.5)
            y -= self.ROW
        for it in self.drop.items:
            it.z -= 30                     # in front of every panel

    def _run(self, action):
        # a moment later: the clicked entry is still handling this click, and close() deletes it
        from ursina import invoke

        def go():
            self.close()
            action()
        invoke(go, delay=0.001)

    def tick(self):
        """While a list is open, moving onto another title opens that one (like desktop menus)."""
        from ursina import mouse
        if self.open_i is None:
            return
        e = mouse.hovered_entity
        if e in self.titles:
            i = self.titles.index(e)
            if i != self.open_i:
                self.open(i)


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

    def __init__(self, group, x, y, w, options, current, on_change, h=0.032, prefix="", tooltip=None):
        self.options = list(options)
        self.prefix = prefix
        self.idx = self.options.index(current) if current in self.options else 0
        self.on_change = on_change
        self.btn = button(group, "", x, y, w, h, self.next, tooltip=tooltip)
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
