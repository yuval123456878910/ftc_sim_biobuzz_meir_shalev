"""Plugins: add-ons in plugins/ (a .py file, or a folder with an __init__.py). See plugins/README.md.

A plugin has a setup(sim) function; `sim` is a Plugin object: its methods add windows, tools, field drawings, menu
entries, keys and event functions. Everything a plugin adds is remembered, so turning it off takes it all away.
An error in a plugin turns only that plugin off."""
import ast
import importlib.util
import json
import math
import os
import re
import shutil
import sys
import time
import traceback

from ursina import Entity, Text, color, destroy, mouse, scene

from sim import geometry as G

from .plugin_window import Window, to_color
from .scene import V

EVENTS = ("frame", "step", "gamepad", "shot", "shot_result", "intake", "contact", "foul", "tip", "phase", "opmode", "robot", "reset")
BUILT_IN = ("example_dashboard", "example_measure", "example_balls", "example_challenge", "doits")      # come with the simulator
TAKEN_KEYS = {"escape", "tab", "f1", "f2", "f3", "f4", "f5"}
SLOW_MS = 6.0                        # a plugin that takes longer than this per frame is called slow in the menu
TEMPLATE = '''"""{title}

What it does, in one line (this text is shown in the Plugins menu)."""


def setup(sim):
    """Runs once when the plugin is turned on. The guide is plugins/README.md."""
    win = sim.window("{title}")
    win.text(lambda: f"Robot: {{sim.robot.x:.0f}}, {{sim.robot.y:.0f}} in")
    win.text(lambda: f"Balls in the robot: {{len(sim.robot.stored)}}")
    win.button("Say hello", lambda: sim.status("Hello from {title}!"))

    def shot_result(shot):
        sim.status(shot["result"])

    sim.on("shot_result", shot_result)
'''


class Draw:
    """Lines and labels on the field, drawn again every frame. Inches: x, y on the floor (the middle is 0, 0), z = up."""

    def __init__(self):
        from .overlay import _line_entity, hide_from_robot_cameras
        self._hide = hide_from_robot_cameras
        self._e = _line_entity(3)
        self._hide(self._e)
        self._labels, self._v, self._c, self._t = [], [], [], []

    def line(self, x1, y1, x2, y2, color="yellow", z=0.4, z2=None):
        c = to_color(color)
        self._v += [(x1, y1, z), (x2, y2, z if z2 is None else z2)]
        self._c += [c, c]

    def path(self, points, color="yellow", z=0.4):
        for a, b in zip(points, points[1:]):
            self.line(a[0], a[1], b[0], b[1], color, z)

    def circle(self, x, y, r, color="yellow", z=0.4, sides=32):
        self.path([(x + r * math.cos(k * math.tau / sides), y + r * math.sin(k * math.tau / sides)) for k in range(sides + 1)],
                  color, z)

    def rect(self, x1, y1, x2, y2, color="yellow", z=0.4):
        self.path([(x1, y1), (x2, y1), (x2, y2), (x1, y2), (x1, y1)], color, z)

    def arrow(self, x1, y1, x2, y2, color="yellow", z=0.4):
        self.line(x1, y1, x2, y2, color, z)
        a, n = math.atan2(y2 - y1, x2 - x1), min(5.0, math.hypot(x2 - x1, y2 - y1) * 0.4)
        for d in (2.6, -2.6):
            self.line(x2, y2, x2 + n * math.cos(a + d), y2 + n * math.sin(a + d), color, z)

    def text(self, x, y, text, color="white", z=6.0, size=1.0):
        self._t.append((x, y, z, str(text), to_color(color), size))

    def _flush(self):
        from .overlay import _set_lines
        _set_lines(self._e, [V(*p) for p in self._v], self._c, (tuple(self._v), tuple(tuple(c) for c in self._c)))
        while len(self._labels) < len(self._t):
            t = Text(parent=scene, text="", origin=(0, 0), billboard=True)
            self._hide(t)
            self._labels.append(t)
        for i, t in enumerate(self._labels):
            if i < len(self._t):
                x, y, z, txt, c, size = self._t[i]
                if getattr(t, "_key", None) != (x, y, z, size):
                    t._key = (x, y, z, size)
                    t.position, t.scale = V(x, y, z), 100 * size
                if getattr(t, "raw_text", None) != txt:
                    t.text = txt
                if t.color != c:
                    t.color = c
                t.enabled = True
            elif t.enabled:
                t.enabled = False
        self._v, self._c, self._t = [], [], []

    def _destroy(self):
        for e in [self._e] + self._labels:
            destroy(e)


class Plugin:
    """What a plugin's setup(sim) gets."""

    def __init__(self, manager, pid, path):
        self.manager, self.id, self.path = manager, pid, path
        self.folder = os.path.dirname(path)
        self.name, self.about = describe(path)
        self.on_now, self.problem, self.module = False, "", None
        self.ms = 0.0
        self._clear()

    def _clear(self):
        self.windows, self.tools, self.overlays, self.items, self.keys, self.entities = [], [], [], [], {}, []
        self.events = {e: [] for e in EVENTS}
        self.draw = None

    # ---------------------------------------------------------------- the simulator
    @property
    def app(self):
        """The whole simulator program (app/simulator_app.py). Its insides can change between versions."""
        return self.manager.app

    @property
    def world(self):
        return self.app.world

    @property
    def robot(self):
        return self.app.robot

    @property
    def match(self):
        return self.app.match

    @property
    def time(self):
        """The simulator's clock in seconds (stands still while paused)."""
        return self.world.time

    @property
    def gamepad1(self):
        return self.app.gamepad1

    @property
    def gamepad2(self):
        return self.app.gamepad2

    @property
    def telemetry(self):
        """The telemetry lines on the Driver Station now."""
        r = self.app.runner
        return list(r.telemetry.lines) if r else []

    @property
    def opmode(self):
        """(name, "init" | "running" | "stopped" | "finished") of the OpMode, or (None, None)."""
        r = self.app.runner
        return (r.name, r.state) if r else (None, None)

    @property
    def balls(self):
        """The balls that lie or fly on the field: [(kind, x, y, z)], kind is "pollen", "red nectar" or "blue nectar"."""
        w = self.world
        return [(G.KIND_NAMES[int(w.kind[b])], *(float(v) for v in w.pos[b]))
                for b in range(w.n) if w.state[b] == 0]

    def status(self, text, error=False):
        """Show a message at the bottom of the screen."""
        self.app.status(str(text), error=error)

    def log(self, text):
        """Add a line to the EVENTS list (and the run report)."""
        self.world.log(str(text))

    def move_robot(self, x, y, heading=None):
        """Put the robot somewhere (inches, degrees)."""
        self.robot.set_pose(float(x), float(y), None if heading is None else math.radians(heading))
        self.robot.vx = self.robot.vy = self.robot.w = 0.0

    def add_ball(self, kind, x, y, z=None):
        """Put a new ball on the field: "pollen", "red nectar", "blue nectar", or "nectar" (your alliance's color)."""
        kinds = {name: k for k, name in G.KIND_NAMES.items()}
        kinds["nectar"] = kinds[self.robot.alliance + " nectar"]
        if kind not in kinds:
            raise ValueError(f"kind is one of: {', '.join(kinds)}")
        return self.world.spawn_ball(kinds[kind], float(x), float(y), z)

    def run_opmode(self, name, start=True):
        """INIT the OpMode with this name, and START it."""
        a = self.app
        for kind, pool, cyc in (("auto", a.autos, a.auto_cycle), ("teleop", a.teleops, a.tele_cycle)):
            if name in [c._opmode_name for c in pool]:
                cyc.set_options(cyc.options, name)
                a.init_opmode(kind)
                if start:
                    a.start_opmode()
                return
        raise ValueError(f"no OpMode named '{name}'")

    def stop_opmode(self):
        self.app.stop_opmode()

    # ---------------------------------------------------------------- adding things
    def window(self, title, width=0.36, x=None, y=None, open=True):
        """A new window. The user can drag and close it; the Window menu opens it again."""
        k = sum(len(p.windows) for p in self.manager.plugins)
        saved = self.manager.store(self.id).get("windows", {}).get(title, {})
        w = Window(self, title, width, -0.38 + 0.03 * (k % 8) if x is None else x, 0.4 - 0.04 * (k % 8) if y is None else y)
        self.windows.append(w)
        w.is_open = bool(saved.get("open", open))
        if "x" in saved:
            w._to(saved["x"], saved["y"])
        self.manager.window_changed(w, save=False)
        return w

    def tool(self, name, on_click=None, on_drag=None, on_release=None, on_move=None, tip="", on_pick=None):
        """A mouse tool for the field (Tools menu). The functions get the field spot (x, y) in inches."""
        self.tools.append(dict(name=name, click=on_click, drag=on_drag, release=on_release, move=on_move, tip=tip, pick=on_pick,
                               plugin=self))

    def overlay(self, name, on_draw, on=True, tip=""):
        """Draw on the field: on_draw(draw) runs every frame while it is switched on (Tools menu)."""
        on = self.manager.store(self.id).get("overlays", {}).get(name, on)
        self.overlays.append(dict(name=name, fn=on_draw, on=bool(on), tip=tip))

    def menu(self, text, action, tip="", checked=None):
        """An entry in the Tools menu. checked = a function returning True / False, for a check mark."""
        self.items.append(dict(text=text, action=action, tip=tip, checked=checked))

    def key(self, key, action):
        """Run action() when a key is pressed, for example "f8" or "k"."""
        key = key.lower()
        if key in TAKEN_KEYS or "mouse" in key or "scroll" in key:
            raise ValueError(f"the simulator uses the key '{key}' itself")
        for p in self.manager.plugins:
            if key in p.keys and p is not self:
                raise ValueError(f"the plugin '{p.name}' already uses the key '{key}'")
        self.keys[key] = action

    def on(self, event, fn):
        """Run a function when something happens. The events are in plugins/README.md."""
        if event not in self.events:
            raise ValueError(f"unknown event '{event}'. Use one of: {', '.join(EVENTS)}")
        self.events[event].append(fn)

    def entity(self, x=0.0, y=0.0, z=0.0, robot_sees=False, **kw):
        """A 3D object on the field (an Ursina Entity). x, y, z in inches; scale is (length x, up, length y)."""
        e = Entity(position=V(x, y, z), **kw)
        if not robot_sees:
            from .overlay import hide_from_robot_cameras
            hide_from_robot_cameras(e)
        self.entities.append(e)
        return e

    def place(self, entity, x, y, z=0.0, heading=None):
        """Move an entity (inches, degrees)."""
        entity.position = V(x, y, z)
        if heading is not None:
            entity.rotation_y = -heading

    def get(self, key, default=None):
        """A value this plugin saved with set(), also from last time."""
        return self.manager.store(self.id).get("values", {}).get(key, default)

    def set(self, key, value):
        """Save a value (number, text, list, dict) for next time."""
        json.dumps(value)                                   # a clear error now, not a broken file later
        self.manager.store(self.id).setdefault("values", {})[key] = value
        self.manager.save()

    # ---------------------------------------------------------------- running it safely
    def call(self, fn, *a):
        """Run one of the plugin's functions. An error turns this plugin off, nothing else."""
        if fn is None or not self.on_now:
            return None
        t = time.perf_counter()
        try:
            return fn(*a)
        except Exception:
            self.manager.failed(self, traceback.format_exc())
        finally:
            self._spent = getattr(self, "_spent", 0.0) + time.perf_counter() - t


def describe(path):
    """(name, one line about it) from the text at the top of the file, without running it."""
    base = os.path.basename(os.path.dirname(path)) if os.path.basename(path) == "__init__.py" else os.path.basename(path)[:-3]
    try:
        with open(path, encoding="utf-8") as f:
            doc = ast.get_docstring(ast.parse(f.read())) or ""
    except (OSError, SyntaxError, ValueError):
        doc = ""
    lines = [ln.strip() for ln in doc.splitlines() if ln.strip()]
    return (lines[0].rstrip(".")[:40] if lines else base.replace("_", " ").capitalize(), " ".join(lines[1:])[:200])


class PluginManager:
    def __init__(self, app, root, load=True):
        self.app = app
        self.dir = os.path.join(root, "plugins")
        self.file = os.path.join(root, "tuning", "plugins.json")
        self.plugins, self.tool = [], None
        self._later, self._order, self._hud, self._frames, self._t = [], [], 0.0, 0, time.perf_counter()
        self._opmode = (None, None)
        self.blocked = ""
        try:
            with open(self.file, encoding="utf-8") as f:
                self.data = json.load(f)
            self.data["plugins"].items()
        except (OSError, ValueError, KeyError, AttributeError, TypeError):
            self.data = {"on": [], "trusted": [], "plugins": {}}
        self._listen()
        self.scan()
        if not load:
            self.blocked = "Plugins are off (started with --no-plugins)"
            return
        crashed = self.data.pop("starting", None)            # it took the whole simulator down last time
        if crashed in self.data.get("on", []):
            self.data["on"].remove(crashed)
            self.save()
            app.status(f"The plugin {crashed} stopped the simulator from starting last time, so it is off now.", error=True,
                       seconds=20)
        for p in list(self.plugins):
            if p.id in self.data.get("on", []):
                self.start(p)

    # ---------------------------------------------------------------- the file with choices and saved values
    def store(self, pid):
        return self.data["plugins"].setdefault(pid, {})

    def save(self):
        try:
            os.makedirs(os.path.dirname(self.file), exist_ok=True)
            with open(self.file + ".tmp", "w", encoding="utf-8") as f:
                json.dump(self.data, f, indent=1)
            os.replace(self.file + ".tmp", self.file)
        except OSError:
            pass

    # ---------------------------------------------------------------- finding, turning on and off
    def scan(self):
        """Look for plugins in plugins/ (new ones are added, gone ones are turned off)."""
        found = {}
        for f in sorted(os.listdir(self.dir)) if os.path.isdir(self.dir) else []:
            p = os.path.join(self.dir, f)
            if f.startswith((".", "_")):
                continue
            if f.endswith(".py"):
                found[f[:-3]] = p
            elif os.path.isfile(os.path.join(p, "__init__.py")):
                found[f] = os.path.join(p, "__init__.py")
        for p in list(self.plugins):
            if found.get(p.id) != p.path:
                self.stop(p)
                self.plugins.remove(p)
        have = {p.id for p in self.plugins}
        self.plugins += [Plugin(self, i, path) for i, path in found.items() if i not in have]
        self.plugins.sort(key=lambda p: p.name.lower())

    def start(self, p):
        self.stop(p)
        p.name, p.about = describe(p.path)
        p.problem, p.ms, p._spent = "", 0.0, 0.0
        p.stamp = self._stamp(p)
        mod = "sim_plugin_" + re.sub(r"\W", "_", p.id)
        self.data["starting"] = p.id
        self.save()
        try:
            for m in [m for m in sys.modules if m == mod or m.startswith(mod + ".")]:
                del sys.modules[m]
            pkg = [p.folder] if os.path.basename(p.path) == "__init__.py" else None
            spec = importlib.util.spec_from_file_location(mod, p.path, submodule_search_locations=pkg)
            p.module = importlib.util.module_from_spec(spec)
            sys.modules[mod] = p.module
            p.on_now = True
            spec.loader.exec_module(p.module)
            if not callable(getattr(p.module, "setup", None)):
                raise ValueError("the plugin has no setup(sim) function")
            p.module.setup(p)
        except (Exception, SystemExit):
            self.failed(p, traceback.format_exc())
        self.data.pop("starting", None)
        self.save()
        return p.on_now

    def stop(self, p):
        """Take away everything the plugin added."""
        if not p.on_now:
            return
        fn = getattr(p.module, "teardown", None)
        if callable(fn) and not p.problem:
            try:
                fn(p)
            except Exception:
                p.problem = traceback.format_exc()
        p.on_now = False
        if self.tool and self.tool["plugin"] is p:
            self.tool = None
        old = list(p.windows), list(p.entities), p.draw
        for w in old[0]:
            w._set_shown(False)
        self._order = [w for w in self._order if w._p is not p]
        p._clear()

        def clean():                                    # later: maybe one of its own buttons is being clicked
            for w in old[0]:
                w._destroy()
            for e in old[1]:
                try:
                    destroy(e)
                except Exception:
                    pass
            if old[2]:
                old[2]._destroy()
        self.later(clean)

    def failed(self, p, tb):
        p.problem = tb
        mine = [ln.strip() for ln in tb.splitlines() if p.folder in ln]
        where = re.search(r"line (\d+)", mine[-1]) if mine else None
        last = tb.strip().splitlines()[-1]
        print(f"Plugin {p.id}:\n{tb}", file=sys.stderr)
        self.stop(p)
        self.app.status(f"The plugin \"{p.name}\" had an error and is off now: {last}"[:170]
                        + (f" (line {where.group(1)})" if where else ""), error=True, seconds=20)

    def set_on(self, p, on):
        """The user's choice from the menu."""
        ids = self.data.setdefault("on", [])
        if on and p.id not in BUILT_IN and p.id not in self.data.setdefault("trusted", []):
            from . import dialogs
            came = self.data.get("github", {}).get(p.id)
            if not dialogs.ask_yes_no("Turn on this plugin?", f"\"{p.name}\" is a program that runs on this computer. It can do "
                                      "anything you can do, also with your files. Turn it on only if you wrote it or trust the "
                                      f"person who did.\n\nFile: {p.path}" + (f"\nFrom: {came['link']}" if came else "") + "\n\nTurn it on?"):
                return
            self.data["trusted"].append(p.id)
        if p.id in ids:
            ids.remove(p.id)
        if on:
            ids.append(p.id)
            if self.start(p):
                self.app.status(f"Plugin on: {p.name}" + (". Look in the Tools and Window menus." if p.tools or p.items or p.overlays
                                                          else ""))
        else:
            self.stop(p)
            p.problem = ""
            self.app.status(f"Plugin off: {p.name}")
        self.save()

    @staticmethod
    def _stamp(p):
        files = [p.path] if os.path.basename(p.path) != "__init__.py" else \
            [os.path.join(d, f) for d, _, fs in os.walk(p.folder) for f in fs if f.endswith(".py")]
        try:
            return sorted((f, os.stat(f).st_mtime_ns, os.stat(f).st_size) for f in files)
        except OSError:
            return None

    def reload(self, only_changed=False):
        """Start the plugins that are on again, with their newest code."""
        self.scan()
        n = 0
        for p in list(self.plugins):
            if p.id in self.data.get("on", []) and not self.blocked and \
                    (not only_changed or self._stamp(p) != getattr(p, "stamp", None)):
                n += bool(self.start(p))
        return n

    # ---------------------------------------------------------------- windows
    def later(self, fn):
        self._later.append(fn)

    def window_changed(self, w, save=True):
        if w.is_open:
            self._order = [x for x in self._order if x is not w] + [w]
            self._stack()
        w._set_shown(w.is_open and not getattr(self.app, "panels_hidden", False))
        if save:
            self.store(w._p.id).setdefault("windows", {})[w.title] = {"x": round(w.x, 4), "y": round(w.y, 4), "open": w.is_open}
            self.save()

    def _stack(self):
        """The window clicked last is in front. All are in front of the panels and behind the menus."""
        step = min(1.5, 16.0 / max(1, len(self._order)))
        for i, w in enumerate(self._order):
            w._move(0, 0, -(11.0 + step * i) - w._z)

    # ---------------------------------------------------------------- events
    def emit(self, event, *a):
        for p in list(self.plugins):
            if p.on_now:
                for fn in list(p.events[event]):
                    p.call(fn, *a)

    def _listen(self):
        rec, w = self.app.recorder, self.app.world
        rec.listeners.append(self.emit)
        tip = w.on_tip

        def on_tip(hive):
            tip(hive)
            self.emit("tip", hive.alliance)
        w.on_tip = on_tip
        self.app.match.listeners.append(lambda phase: self.emit("phase", phase))

    def wants(self, event):
        return any(p.on_now and p.events[event] for p in self.plugins)

    # ---------------------------------------------------------------- every frame, keys and mouse
    def tick(self, dt):
        todo, self._later = self._later, []
        for fn in todo:
            fn()
        on = [p for p in self.plugins if p.on_now]
        if not on:
            return
        hidden = getattr(self.app, "panels_hidden", False)
        for w in self._order:
            w._set_shown(w.is_open and not hidden)
            if w._drag_tick():
                self.window_changed(w)
        r = self.app.runner
        now = (r.name, r.state) if r else (None, None)
        if now != self._opmode:
            self._opmode = now
            self.emit("opmode", *now)
        self.emit("frame", dt)
        self._tool_tick()
        self._hud -= dt
        if self._hud <= 0:
            self._hud = 0.1
            for w in list(self._order):
                if w._shown:
                    w._p.call(w._tick)
        for p in on:
            self._draw(p)
        self._frames += 1
        t = time.perf_counter()
        if t - self._t >= 1.0:
            for p in on:
                p.ms, p._spent = 1000.0 * getattr(p, "_spent", 0.0) / self._frames, 0.0
            self._frames, self._t = 0, t

    def _draw(self, p):
        show = [o for o in p.overlays if o["on"]] if self.app.mode != "editor" and not self.app.rp else []
        if not show and p.draw is None:
            return
        if p.draw is None:
            p.draw = Draw()
        for o in show:
            p.call(o["fn"], p.draw)
            if not p.on_now:
                return
        p.call(p.draw._flush)

    def _tool_tick(self):
        t = self.tool
        if not t or self.app.rp or not (t["move"] or t["drag"]) or (self.app.over_ui() and not t.get("down")):
            return
        from .camera_ctl import ground_point
        spot = ground_point()
        if spot:
            t["plugin"].call(t["drag"] if t.get("down") else t["move"], *spot)

    def pick_tool(self, t):
        self.tool = None if t is None or t is self.tool else t
        if self.tool:
            t["down"] = False
            self.app.status(f"Tool: {t['name']}. {t['tip']} Esc puts it away.".replace("  ", " "), seconds=12)
            t["plugin"].call(t["pick"])

    def input(self, key):
        """True when a plugin used this key or click."""
        if key == "left mouse down":
            for w in reversed(self._order):
                if w._shown and w._press():
                    self.window_changed(w, save=False)              # in front
                    return False                                    # its button still gets the click
        t = self.tool
        if t and self.app.mode != "editor" and not self.app.rp:
            if key == "escape":
                self.pick_tool(None)
                self.app.status("Tool put away")
                return True
            if key in ("left mouse down", "left mouse up"):
                from .camera_ctl import ground_point
                down = key.endswith("down")
                if down and self.app.over_ui() or not down and not t.get("down"):
                    return False
                t["down"] = down
                spot = ground_point()
                if spot:
                    t["plugin"].call(t["click"] if down else t["release"], *spot)
                return True
        for p in self.plugins:
            if p.on_now and key in p.keys:
                p.call(p.keys[key])
                return True
        return False

    # ---------------------------------------------------------------- menus
    def menu_plugins(self):
        I = self.app._item
        out = []
        shown = self.plugins[:16]
        for p in shown:
            note = " (error)" if p.problem else (f" (slow: {p.ms:.0f} ms)" if p.ms > SLOW_MS else "")
            out.append(I(p.name[:34 - len(note)] + note, lambda p=p: self.set_on(p, not p.on_now), check=p.on_now,
                         enabled=not self.blocked, tip=p.about or "Turn this plugin on or off."))
        if len(self.plugins) > len(shown):
            out.append(I("All plugins...", self.pick_plugins, enabled=not self.blocked, tip="The whole list."))
        if self.blocked:
            out.append(I(self.blocked, lambda: None, enabled=False))
        bad = [p for p in self.plugins if p.problem]
        return out + [None,
                      I("Show plugin errors...", self.show_problems, enabled=bool(bad),
                        tip="What went wrong in a plugin, with the line in its file."),
                      I("Reload plugins", self.reload_now, enabled=not self.blocked, tip="After you changed a plugin. F5 does it too."),
                      None,
                      I("Add a plugin...", self.add_plugin, enabled=not self.blocked,
                        tip="Add a plugin someone gave you (.py or .zip)."),
                      I("Add from GitHub...", self.add_from_github, enabled=not self.blocked,
                        tip="Paste the link of a GitHub repository, or of a folder or file in it."),
                      I("Update GitHub plugins", self.update_from_github, enabled=bool(self.from_github()) and not self.blocked,
                        tip="Look for newer versions of the plugins you added from GitHub. It asks before it changes one."),
                      I("Make a new plugin...", self.new_plugin, enabled=not self.blocked,
                        tip="Makes a small working plugin for you to change."),
                      I("Open the plugins folder", self.open_folder, tip="The plugin files. README.md there is the guide.")]

    def menu_tools(self):
        I = self.app._item
        out = []
        for p in self.plugins:
            if not p.on_now:
                continue
            for t in p.tools:
                out.append(I(t["name"], lambda t=t: self.pick_tool(t), check=self.tool is t, tip=t["tip"] or "Mouse tool. Esc puts it away."))
            for o in p.overlays:
                out.append(I("Show " + o["name"], lambda p=p, o=o: self.toggle_overlay(p, o), check=o["on"],
                             tip=o["tip"] or "Drawn on the field."))
            for m in p.items:
                out.append(I(m["text"], lambda p=p, m=m: p.call(m["action"]), tip=m["tip"],
                             check=bool(p.call(m["checked"])) if m["checked"] else None))
        return out[:27] or [I("No tools yet. Turn on a plugin", lambda: None, enabled=False,
                              tip="Plugins menu: click one to turn it on.")]

    def menu_windows(self):
        """Lines for the Window menu."""
        ws = [w for p in self.plugins if p.on_now for w in p.windows]
        return [None] + [self.app._item(w.title, w.toggle, check=w.is_open, tip="A window of the plugin " + w._p.name + ".")
                         for w in ws[:16]] if ws else []

    def toggle_overlay(self, p, o):
        o["on"] = not o["on"]
        self.store(p.id).setdefault("overlays", {})[o["name"]] = o["on"]
        self.save()

    def pick_plugins(self):
        from . import dialogs
        k = dialogs.pick_many("Plugins", "Tick the plugins that should be on:", [p.name for p in self.plugins],
                              [p.on_now for p in self.plugins], ok="OK")
        if k is not None:
            for i, p in enumerate(list(self.plugins)):
                if (i in k) != p.on_now:
                    self.set_on(p, i in k)

    def reload_now(self):
        n = self.reload()
        if not any(p.problem for p in self.plugins):
            self.app.status(f"Reloaded {n} plugin{'s' if n != 1 else ''}")

    def show_problems(self):
        from . import dialogs
        dialogs.show_info("Plugin errors", "\n\n".join(f"{p.name}  ({p.path})\n{p.problem.strip()[-900:]}"
                                                       for p in self.plugins if p.problem)[:3500])

    def add_plugin(self):
        """Copy a plugin file into plugins/ and offer to turn it on."""
        from . import dialogs
        import zipfile
        src = dialogs.open_file("Choose a plugin", [("Plugins", "*.py *.zip"), ("All files", "*.*")], initialdir=os.path.expanduser("~"))
        if not src:
            return
        name, ext = os.path.splitext(os.path.basename(src))
        pid = re.sub(r"\W+", "_", name).strip("_") or "plugin"
        ext = ext.lower()
        if ext not in (".py", ".zip"):
            self.app.status("A plugin is a .py or .zip file.", error=True)
            return
        dst = os.path.join(self.dir, pid + (".py" if ext == ".py" else ""))
        if os.path.normcase(os.path.abspath(src)) == os.path.normcase(os.path.abspath(dst)):     # it is in plugins/ already
            self.scan()
            p = next((p for p in self.plugins if p.id == pid), None)
            return self.set_on(p, True) if p else None
        if not self._may_add(pid):
            return
        tmp = os.path.join(self.dir, ".adding")
        try:
            os.makedirs(self.dir, exist_ok=True)
            top = src
            if ext == ".zip":
                shutil.rmtree(tmp, ignore_errors=True)
                with zipfile.ZipFile(src) as z:
                    z.extractall(tmp)
                top = tmp                                     # the plugin itself, or one folder with it inside
                while not os.path.isfile(os.path.join(top, "__init__.py")):
                    subs = [d for d in os.listdir(top) if os.path.isdir(os.path.join(top, d)) and not d.startswith(("_", "."))]
                    if len(subs) != 1:
                        self.app.status("This .zip has no plugin in it (a folder with an __init__.py file).", error=True)
                        return
                    top = os.path.join(top, subs[0])
            self._install(top, pid)
        except (OSError, zipfile.BadZipFile) as e:
            self.app.status(f"Could not add the plugin: {e}", error=True)
            return
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
        self.data.get("github", {}).pop(pid, None)
        self.set_on(next(p for p in self.plugins if p.id == pid), True)

    def _there(self, pid):
        return [p for p in (os.path.join(self.dir, pid), os.path.join(self.dir, pid + ".py")) if os.path.exists(p)]

    def _may_add(self, pid):
        """Is this name free, or may the plugin that has it be replaced?"""
        from . import dialogs
        if pid.lower() in BUILT_IN:                           # those are trusted without a question: never other code
            self.app.status(f"{pid} is the name of a plugin that comes with the simulator. Give yours another name.", error=True)
            return False
        return not self._there(pid) or dialogs.ask_yes_no(
            "Replace plugin?", f"There is already a plugin {pid} in plugins/. Replace it? Your changes to it are lost.")

    def _install(self, src, pid):
        """Put a plugin (file or folder) in plugins/ in place of an older one. It stays off, and has to be trusted again."""
        old = next((p for p in self.plugins if p.id == pid), None)
        if old:
            self.stop(old)
            self.plugins.remove(old)
        for t in self._there(pid):
            shutil.rmtree(t) if os.path.isdir(t) else os.remove(t)
        if os.path.isdir(src):
            shutil.copytree(src, os.path.join(self.dir, pid), ignore=shutil.ignore_patterns("__pycache__", ".git*"))
        else:
            shutil.copyfile(src, os.path.join(self.dir, pid + ".py"))
        for k in ("trusted", "on"):
            if pid in self.data.get(k, []):
                self.data[k].remove(pid)
        self.save()
        self.scan()

    # ---------------------------------------------------------------- GitHub
    def _download(self, links, done):
        """Download the repositories of some links in the background, then run done([(link, top, path, commit or error)])."""
        import tempfile
        import threading
        from . import plugin_github as gh
        if getattr(self, "_job", None):
            self.app.status("Still downloading from GitHub...")
            return
        folder, out = tempfile.mkdtemp(prefix="ftc_sim_plugin_"), []

        def work():
            for k, link in enumerate(links):
                try:
                    d = os.path.join(folder, str(k))
                    os.makedirs(d)
                    out.append((link, *gh.download(link, d)))
                except gh.GitHubError as e:
                    out.append((link, None, None, str(e)))
                except Exception as e:
                    out.append((link, None, None, f"The download failed: {e}"))

        def wait():
            if self._job.is_alive():
                self.later(wait)                              # look again in the next frame
                return
            self._job = None
            try:
                done(out)
            except (OSError, gh.GitHubError) as e:
                self.app.status(f"Could not add the plugin: {e}"[:200], error=True, seconds=15)
            finally:
                shutil.rmtree(folder, ignore_errors=True)
        self.app.status("Downloading from GitHub...", seconds=30)
        self._job = threading.Thread(target=work, daemon=True)
        self._job.start()
        self.later(wait)

    def add_from_github(self):
        """Ask for a GitHub link and add the plugin(s) it has."""
        from . import dialogs, plugin_github as gh
        copied = dialogs.clipboard_text().strip()             # Ctrl+V fails in this box with some keyboard layouts (Hebrew)
        ok = len(copied) < 300 and "\n" not in copied and re.match(r"(https?://)?(www\.|raw\.)?github(usercontent)?\.com/\S+$", copied)
        link = dialogs.ask_string("GitHub link of the plugin (repository, folder or file)", copied if ok else "https://github.com/")
        if not link or link.strip() in ("", "https://github.com/"):
            return
        try:
            owner, repo, _ = gh.parse_link(link)
        except gh.GitHubError as e:
            self.app.status(str(e), error=True, seconds=15)
            return

        def done(out):
            _, top, path, commit = out[0]
            if top is None:
                raise gh.GitHubError(commit)
            found = gh.find_plugins(top, path, repo)
            new = [f for f in found if f[0].lower() not in BUILT_IN]
            if not new:
                raise gh.GitHubError("the examples there come with the simulator already" if found else
                                     f"{owner}/{repo} has no plugin there (a .py file with a setup(sim) function)")
            if len(new) > 1:
                k = dialogs.pick_many("Plugins", f"{owner}/{repo} has these plugins. Tick the ones to add:", [f[1] for f in new])
                new = [new[i] for i in k or []]
            for pid, rel in new:
                if self._may_add(pid):
                    src = os.path.join(top, rel)
                    self._install(src, pid)
                    self.data.setdefault("github", {})[pid] = {"link": link.strip(), "path": rel, "commit": commit,
                                                               "print": gh.fingerprint(self._there(pid)[0])}
                    self.save()
                    self.set_on(next(p for p in self.plugins if p.id == pid), True)
            if not new:
                self.app.status("No plugin added")
        self._download([link], done)

    def from_github(self):
        """{plugin id: where it came from} of the plugins that are still there."""
        have = {p.id for p in self.plugins}
        return {k: v for k, v in self.data.get("github", {}).items() if k in have}

    def update_from_github(self):
        """Look for newer versions of the plugins that came from GitHub, and ask before using them."""
        from . import dialogs, plugin_github as gh
        mine = self.from_github()

        def done(out):
            got, news, bad = {o[0]: o for o in out}, [], []
            for pid, g in mine.items():
                _, top, _, commit = got[g["link"]]
                src = os.path.join(top, g["path"]) if top else ""
                here = self._there(pid)
                if not top or not os.path.exists(src):
                    bad.append(f"{pid}: " + (commit if not top else "it isn't in the repository any more"))
                    continue
                tmp = src                                     # compare what would be installed with what was
                if os.path.isdir(src):
                    tmp = src + ".clean"
                    shutil.copytree(src, tmp, ignore=shutil.ignore_patterns("__pycache__", ".git*"))
                if gh.fingerprint(tmp) == g["print"] or not here:
                    continue
                edited = gh.fingerprint(here[0]) != g["print"]
                p = next(p for p in self.plugins if p.id == pid)
                if dialogs.ask_yes_no("Update this plugin?", f"There is a new version of \"{p.name}\" on GitHub.\n{g['link']}\n\n"
                                      "It is new code that runs on this computer: update only if you still trust the person who "
                                      "makes it." + ("\n\nYou changed this plugin yourself. Your changes will be lost." if edited else "")
                                      + "\n\nUpdate it?"):
                    was_on = pid in self.data.get("on", [])
                    self._install(src, pid)
                    g.update(commit=commit, print=gh.fingerprint(self._there(pid)[0]))
                    self.data.setdefault("trusted", []).append(pid)
                    news.append(p.name)
                    if was_on:
                        self.set_on(next(p for p in self.plugins if p.id == pid), True)
                    self.save()
            if bad:
                self.app.status("Not updated: " + "; ".join(bad)[:170], error=True, seconds=20)
            elif not any(p.problem for p in self.plugins if p.id in mine):
                self.app.status("Updated: " + ", ".join(news) if news else "Your GitHub plugins have no other version to use")
        if mine:
            self._download(list(dict.fromkeys(g["link"] for g in mine.values())), done)

    def new_plugin(self):
        from . import dialogs
        name = dialogs.ask_string("Name of your plugin", "My plugin")
        if not name or not name.strip():
            return
        name = re.sub(r"[\"'\\{}\n]", "", name).strip()[:40]
        pid = re.sub(r"\W+", "_", name.lower()).strip("_") or "my_plugin"
        path = os.path.join(self.dir, pid + ".py")
        if os.path.exists(path) or os.path.isdir(path[:-3]):
            self.app.status(f"There is already a plugin {pid} in plugins/. Pick another name.", error=True)
            return
        os.makedirs(self.dir, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(TEMPLATE.format(title=name))
        self.data.setdefault("trusted", []).append(pid)
        self.scan()
        p = next(p for p in self.plugins if p.id == pid)
        self.set_on(p, True)
        dialogs.show_info("Your plugin is ready", f"It is on, with a small window.\n\nChange it in a text editor:\n{path}\n\nThen press "
                                                  "F5 in the simulator. The guide is plugins/README.md.")

    def open_folder(self):
        import subprocess
        os.makedirs(self.dir, exist_ok=True)
        try:
            if os.name == "nt":
                os.startfile(self.dir)
            else:
                subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", self.dir])
        except OSError:
            self.app.status(f"The plugins are in {self.dir}")
