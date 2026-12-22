"""Constants tab (right side): every `static final` number / true-false in the team's Java code.

* Edit: change a value with - / +, then "Apply" rebuilds the code (a copy: the team's files are never changed)
  and restarts the running OpMode with it. Changed values are kept in tuning/java_constants.json.
* Sweep: try a range of values for one constant. For each value the code is rebuilt and a fixed test is run:
    - Shoot test: the robot is put at a few spots near its HIVE (turned a bit off), the TeleOp runs and a
      gamepad control is held (GP2 RT by default) for some seconds. Counts shots, scores, time to the first
      shot and how far the robot turned (a spinning robot turns a lot).
    - Autonomous: the selected autonomous runs its 30 s from the robot's start pose.
  The table is shown in the tab and saved in reports/.
"""
import datetime
import math
import os

from ursina import color

from sim import geometry as G
from sim import java_consts as JC
from sim import shot_tuner
from .widgets import BTN, BTN_GO, BTN_ON, BTN_STOP, UI_ASPECT, Cycle, Group, button, label, panel, step_mult

PAGE = 9
GREY = color.rgb(0.55, 0.57, 0.6)
CHANGED = color.rgb(1, 0.85, 0.3)
VALUE = color.rgb(0.6, 0.9, 1)
SHOOT, AUTO = "Shoot test (TeleOp)", "Autonomous (30 s)"
HOLD = {"GP2 RT": (2, "rt"), "GP1 RT": (1, "rt"), "GP2 A": (2, "a"), "GP1 A": (1, "a"), "GP2 RB": (2, "rb"),
        "nothing": None}
# shoot-test spots: (offset of the spot around the opening's outward direction deg, distance in, robot turned off deg)
SPOTS = [(0, 66, 20), (-25, 60, -20), (25, 72, 20), (-40, 72, -25), (40, 60, 25)]

# LOSS: one number per value, lower = better. It adds up what went wrong, so values can be compared even when
# nothing scores (a shot that misses by 4 in beats one that misses by 40 in). Change the weights here.
LOSS = {
    "miss": 10.0,           # each shot that does not score ...
    "miss_per_in": 0.5,     # ... plus this per inch it passed from the opening's center (closest point)
    "no_shot": 40.0,        # shoot test: no ball fired at all
    "first_s": 2.0,         # shoot test: per second until the first shot
    "turn_deg": 0.1,        # shoot test: per degree turned beyond 60 (spinning)
    "aim_deg": 0.1,         # shoot test: per degree off the aim at the end
    "crash": 100.0,         # the code crashed
    "scored": -6.0,         # autonomous: each ball scored
    "tip": -20.0,           # autonomous: each HIVE tip
}
LOSS_TEXT = {
    SHOOT: "loss per spot = 10 per missed shot + 0.5 per inch it missed by + 40 if no shot + 2 per second to the "
           "first shot + 0.1 per degree turned beyond 60 + 0.1 per degree off aim at the end + 100 if it crashed "
           "(average of the spots)",
    AUTO: "loss = 10 per missed shot + 0.5 per inch it missed by - 6 per ball scored - 20 per HIVE tip + 100 if "
          "it crashed",
}


def _nice_step(v, integer):
    a = abs(float(v)) * 0.1
    if a <= 0:
        return 1 if integer else 0.05
    p = 10 ** math.floor(math.log10(a))
    for m in (5, 2, 1):
        if m * p <= a:
            s = m * p
            break
    else:
        s = p
    return max(1, round(s)) if integer else s


def _fmt(c, v):
    if v is None:
        return "?"
    if isinstance(v, bool) or c.type == "boolean":
        return "true" if v else "false"
    if c.type in ("int", "long", "short", "byte"):
        return str(int(round(v)))
    return f"{v:.4g}"


class ConstTab:
    def __init__(self, app):
        self.app = app
        self.group = Group()
        self.visible = False
        self.consts = []
        self.folder = None
        self.file = "all files"
        self.page = 0
        self.sel = None                    # key of the selected constant
        self.view = "edit"
        self.dirty = False                 # values changed since the last rebuild
        self.sw = {"from": None, "to": None, "steps": 5, "test": SHOOT, "hold": "GP2 RT", "spots": 3,
                   "secs": 6.0}
        self.run = None                    # a sweep while it runs
        self.results = []                  # last sweep: (value, {metric: text})
        self.result_title = ""

    # ------------------------------------------------------------------ data
    def rescan(self):
        self.consts = JC.scan(self.app.opmode_dir)
        folders = self.folders()
        if self.folder not in folders:
            self.folder = self._default_folder(folders)

    def folders(self):
        out = []
        for c in self.consts:
            f = c.rel.split("/")[0] if "/" in c.rel else "(opmodes)"
            if f not in out:
                out.append(f)
        return out

    def _default_folder(self, folders):
        name = self.app.tele_cycle.value
        cls = next((c for c in self.app.teleops if c._opmode_name == name), None)
        src = getattr(cls, "_opmode_file", "") if cls else ""
        for f in folders:
            if src and any(c.rel.startswith(f + "/") and c.rel.endswith("/" + src) for c in self.consts):
                return f
        own = [f for f in folders if f not in ("java", "(opmodes)")]           # uploaded code before the examples
        return own[0] if own else (folders[0] if folders else None)

    def in_folder(self):
        return [c for c in self.consts if (c.rel.split("/")[0] if "/" in c.rel else "(opmodes)") == self.folder]

    def files(self):
        names = []
        for c in self.in_folder():
            n = c.rel.rsplit("/", 1)[-1]
            if n not in names:
                names.append(n)
        return ["all files", "changed only"] + names

    def shown(self):
        cs = self.in_folder()
        ov = JC.overrides()
        if self.file == "changed only":
            return [c for c in self.consts if c.key in ov]
        if self.file != "all files":
            cs = [c for c in cs if c.rel.endswith("/" + self.file) or c.rel == self.file]
        return cs

    def by_key(self, key):
        return next((c for c in self.consts if c.key == key), None)

    def current(self, c):
        """The value the simulator uses now (override or the file's)."""
        ov = JC.overrides()
        return ov[c.key] if c.key in ov else (JC.edit_value(c) if c.editable else c.value)

    # ------------------------------------------------------------------ UI
    def show(self, v):
        self.visible = v
        if v:
            if not self.consts:
                self.rescan()
            self.build()
        else:
            self.group.clear()

    def build(self):
        self.group.clear()
        if not self.visible:
            return
        from ursina import window
        g = self.group
        XR = UI_ASPECT / 2 - 0.36
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        if self.view == "edit":
            self._build_edit(g, x, y)
        else:
            self._build_sweep(g, x, y)

    def _build_edit(self, g, x, y):
        label(g, "JAVA CONSTANTS", x, y, 0.95, color.rgb(1, 0.85, 0.3))
        button(g, "Rescan", x + 0.235, y + 0.004, 0.085, 0.026, on_click=self._rescan_click, text_size=0.62)
        y -= 0.036
        if not self.consts:
            label(g, "No Java constants found under opmodes/.\nUpload your code (left panel), then Rescan.",
                  x, y, 0.62, GREY)
            return
        Cycle(g, x, y, 0.32, self.folders(), self.folder, self._set_folder, h=0.028, prefix="Folder: ")
        y -= 0.032
        files = self.files()
        if self.file not in files:
            self.file = "all files"
        Cycle(g, x, y, 0.32, files, self.file, self._set_file, h=0.028, prefix="File: ")
        y -= 0.04
        cs = self.shown()
        pages = max(1, (len(cs) + PAGE - 1) // PAGE)
        self.page = min(self.page, pages - 1)
        ov = JC.overrides()
        for c in cs[self.page * PAGE:(self.page + 1) * PAGE]:
            sel = c.key == self.sel
            button(g, c.name, x, y, 0.15, 0.027, on_click=lambda c=c: self._select(c),
                   col=BTN_ON if sel else color.rgb(0.13, 0.14, 0.17), text_size=0.5)
            changed = c.key in ov
            val = self.current(c)
            label(g, _fmt(c, val), x + 0.155, y - 0.005, 0.6, CHANGED if changed else (VALUE if c.editable else GREY))
            if c.editable:
                button(g, "-", x + 0.225, y, 0.028, 0.027, on_click=lambda c=c: self._bump(c, -1), text_size=0.8)
                button(g, "+", x + 0.256, y, 0.028, 0.027, on_click=lambda c=c: self._bump(c, +1), text_size=0.8)
                if changed:
                    button(g, "undo", x + 0.287, y, 0.036, 0.027, on_click=lambda c=c: self._reset(c),
                           text_size=0.5, col=color.rgb(0.4, 0.33, 0.12))
            y -= 0.031
        y = 0.405 - 0.108 - PAGE * 0.031 - 0.006
        button(g, "prev", x, y, 0.045, 0.026, on_click=lambda: self._page(-1), text_size=0.6)
        label(g, f"page {self.page + 1}/{pages}   ({len(cs)} constants)", x + 0.052, y - 0.005, 0.58, GREY)
        button(g, "next", x + 0.275, y, 0.045, 0.026, on_click=lambda: self._page(+1), text_size=0.6)
        y -= 0.036
        c = self.by_key(self.sel)
        if c is not None:
            label(g, self._describe(c), x, y, 0.52, color.rgb(0.85, 0.9, 1))
        else:
            label(g, "Click a name to see it (and to sweep it).", x, y, 0.55, GREY)
        y -= 0.105
        n = len(ov)
        button(g, "Apply: rebuild + restart OpMode", x, y, 0.32, 0.032, on_click=self.apply,
               col=BTN_GO if self.dirty else BTN, text_size=0.62)
        y -= 0.037
        button(g, f"Undo all ({n})", x, y, 0.155, 0.03, on_click=self._reset_all, text_size=0.6)
        button(g, "Sweep this...", x + 0.165, y, 0.155, 0.03, on_click=self._to_sweep,
               col=BTN_ON if c is not None and c.editable and c.type != "boolean" else BTN, text_size=0.6)
        y -= 0.036
        label(g, "Your Java files are never changed: the simulator\ncompiles a copy with these values.",
              x, y, 0.5, GREY)

    def _describe(self, c):
        where = f"{c.rel.rsplit('/', 1)[-1]} line {c.line}"
        lines = [f"{c.cls}.{c.name}  ({c.type}, {where})", f"in the file: {c.expr}"]
        if c.kind == "inner":
            lines.append("you change the number inside it")
        elif c.kind == "expr":
            lines.append("changing it turns it into one number")
        elif c.kind == "derived":
            lines.append("made from " + ", ".join(c.uses) + ": change those")
        if c.key in JC.overrides():
            lines.append(f"simulator uses: {_fmt(c, self.current(c))}")
        if c.comment:
            lines.append("// " + c.comment[:48])
        return "\n".join(lines[:5])

    def _rescan_click(self):
        self.rescan()
        self.build()
        self.app.status(f"Found {len(self.consts)} constants in the Java code")

    def _set_folder(self, v):
        self.folder, self.file, self.page = v, "all files", 0
        self.build()

    def _set_file(self, v):
        self.file, self.page = v, 0
        self.build()

    def _page(self, d):
        pages = max(1, (len(self.shown()) + PAGE - 1) // PAGE)
        self.page = (self.page + d) % pages
        self.build()

    def _select(self, c):
        self.sel = c.key
        self.build()

    def _bump(self, c, sgn):
        if self.run:
            return
        self.sel = c.key
        v = self.current(c)
        if c.type == "boolean":
            nv = not bool(v)
        else:
            integer = c.type in ("int", "long", "short", "byte")
            nv = float(v) + sgn * _nice_step(v if v else 1.0, integer) * step_mult()
            nv = int(round(nv)) if integer else round(nv, 6)
        JC.set_override(c, nv)
        self.dirty = True
        self.build()

    def _reset(self, c):
        JC.clear_overrides([c.key])
        self.dirty = True
        self.build()

    def _reset_all(self):
        if JC.overrides():
            JC.clear_overrides()
            self.dirty = True
        self.build()

    def apply(self):
        """Rebuild the Java code with the values, then restart the OpMode that was running."""
        app = self.app
        r = app.runner
        kind = None
        if r is not None and r.state in ("init", "running"):
            kind = "auto" if r.cls in app.autos else "teleop"
            was_running = r.state == "running"
        app.stop_opmode()
        app.load_opmodes()
        self.dirty = False
        n = len(JC.overrides())
        if app.error_text and not app.error_text.startswith("Note:"):
            self.build()
            return
        if kind:
            if app.init_opmode(kind) and was_running:
                app.start_opmode()
        app.status(f"Rebuilt the Java code with {n} changed constant(s)" + (" and restarted the OpMode" if kind else ""))
        self.build()

    # ------------------------------------------------------------------ sweep UI
    def _to_sweep(self):
        c = self.by_key(self.sel)
        if c is None or not c.editable or c.type == "boolean":
            self.app.status("Click a constant with a number first (not true/false, not one made from others)")
            return
        v = float(self.current(c))
        integer = c.type in ("int", "long", "short", "byte")
        if self.sw.get("key") != c.key:
            st = _nice_step(v if v else 1.0, integer) * 2
            self.sw.update({"key": c.key, "from": v - 2 * st, "to": v + 2 * st, "steps": 5})
            if v > 0 and self.sw["from"] <= 0:
                self.sw["from"] = v / 2
        self.view = "sweep"
        self.build()

    def _build_sweep(self, g, x, y):
        c = self.by_key(self.sw.get("key"))
        label(g, "SWEEP", x, y, 0.95, color.rgb(1, 0.85, 0.3))
        button(g, "Back", x + 0.235, y + 0.004, 0.085, 0.026, on_click=self._to_edit, text_size=0.62)
        y -= 0.036
        if c is None:
            label(g, "Pick a constant in the list first.", x, y, 0.6, GREY)
            return
        label(g, f"{c.name}  ({c.rel.rsplit('/', 1)[-1]}, now {_fmt(c, self.current(c))})", x, y, 0.58, VALUE)
        y -= 0.034
        integer = c.type in ("int", "long", "short", "byte")
        st = _nice_step(self.current(c) or 1.0, integer)
        for key, cap, step in (("from", "From", st), ("to", "To", st), ("steps", "Values", 1)):
            label(g, cap, x, y - 0.005, 0.62)
            val = self.sw[key]
            label(g, str(int(val)) if key == "steps" or integer else f"{val:.4g}", x + 0.13, y - 0.005, 0.62, VALUE)
            button(g, "-", x + 0.225, y, 0.03, 0.026, on_click=lambda k=key, s=step: self._sw_bump(k, -s), text_size=0.8)
            button(g, "+", x + 0.26, y, 0.03, 0.026, on_click=lambda k=key, s=step: self._sw_bump(k, +s), text_size=0.8)
            y -= 0.031
        Cycle(g, x, y, 0.32, [SHOOT, AUTO], self.sw["test"], lambda v: self._sw_set("test", v), h=0.028,
              prefix="Test: ")
        y -= 0.032
        if self.sw["test"] == SHOOT:
            Cycle(g, x, y, 0.155, list(HOLD), self.sw["hold"], lambda v: self._sw_set("hold", v), h=0.028,
                  prefix="Hold ")
            Cycle(g, x + 0.165, y, 0.155, ["1", "2", "3", "4", "5"], str(self.sw["spots"]),
                  lambda v: self._sw_set("spots", int(v)), h=0.028, prefix="Spots: ")
            y -= 0.032
            label(g, "Seconds per spot", x, y - 0.005, 0.62)
            label(g, f"{self.sw['secs']:.0f}", x + 0.15, y - 0.005, 0.62, VALUE)
            button(g, "-", x + 0.225, y, 0.03, 0.026, on_click=lambda: self._sw_bump("secs", -1), text_size=0.8)
            button(g, "+", x + 0.26, y, 0.03, 0.026, on_click=lambda: self._sw_bump("secs", +1), text_size=0.8)
            y -= 0.031
            op = self.app.tele_cycle.value
        else:
            op = self.app.auto_cycle.value
        n = int(self.sw["steps"])
        per = (self.sw["secs"] + 2.0) * self.sw["spots"] if self.sw["test"] == SHOOT else 32.0
        label(g, f"OpMode: {op}\n~{n * (per + 3) / 60:.1f} min (the sim runs at its normal speed)", x, y, 0.52, GREY)
        y -= 0.045
        if self.run:
            button(g, "Stop", x, y, 0.32, 0.034, on_click=self.stop_sweep, col=BTN_STOP)
        else:
            button(g, "Run sweep", x, y, 0.155, 0.034, on_click=self.start_sweep, col=BTN_GO)
            button(g, "Find best (3 rounds)", x + 0.165, y, 0.155, 0.034, on_click=self.find_best, col=BTN_ON,
                   text_size=0.55)
        y -= 0.042
        self.progress = label(g, self._progress_text(), x, y, 0.55, CHANGED)
        y -= 0.035
        if self.results:
            label(g, self.result_title + "\n" + self._table(), x, y, 0.5, color.rgb(0.9, 0.95, 1),
                  font="VeraMono.ttf")
            if not self.run and self.best() is not None:
                button(g, "Use best value", x, -0.33, 0.155, 0.03, on_click=self.use_best, col=BTN_GO, text_size=0.55)
            label(g, "loss: lower = better (see README)", x + 0.165, -0.336, 0.45, GREY)

    def _to_edit(self):
        self.view = "edit"
        self.build()

    def _sw_set(self, k, v):
        self.sw[k] = v
        if k == "test":
            self.sw["secs"] = 6.0
        self.build()

    def _sw_bump(self, k, d):
        if self.run:
            return
        if k == "steps":
            self.sw[k] = max(2, min(9, int(self.sw[k] + d)))
        elif k == "secs":
            self.sw[k] = max(2.0, min(20.0, self.sw[k] + d))
        else:
            self.sw[k] = round(self.sw[k] + d * step_mult(), 6)
        self.build()

    def _progress_text(self):
        r = self.run
        if not r:
            return ""
        return r.get("msg", "")

    # ------------------------------------------------------------------ sweep run
    def find_best(self):
        """Search: sweep the range, then twice more between the best value's neighbours."""
        self.search = {"round": 1, "rounds": 3, "rows": []}
        self.start_sweep(keep_search=True)

    def start_sweep(self, vals=None, keep_search=False):
        app = self.app
        c = self.by_key(self.sw.get("key"))
        if c is None:
            return
        if not keep_search:
            self.search = None
        app.paused = False
        if app.mode != "sandbox":
            app.set_mode("sandbox")
        kind = "teleop" if self.sw["test"] == SHOOT else "auto"
        if app._cls(kind) is None:
            app.status(f"Pick a{'' if kind == 'auto' else ''} {'TeleOp' if kind == 'teleop' else 'Autonomous'} in the left panel first",
                       error=True)
            return
        if vals is None:
            n = int(self.sw["steps"])
            a, b = float(self.sw["from"]), float(self.sw["to"])
            vals = [a + (b - a) * i / (n - 1) for i in range(n)]
        if c.type in ("int", "long", "short", "byte"):
            vals = sorted(set(int(round(v)) for v in vals))
        ov = JC.overrides()
        spots = SPOTS[:int(self.sw["spots"])] if kind == "teleop" else [None]
        self.run = {"c": c, "kind": kind, "vals": vals, "vi": 0, "spots": spots, "si": 0, "phase": "compile",
                    "had": ov.get(c.key), "rows": [], "cur": [], "msg": "starting...",
                    "opmode": (app.tele_cycle if kind == "teleop" else app.auto_cycle).value}
        self.results = list(self.search["rows"]) if getattr(self, "search", None) else []
        self.result_title = ""
        self.build()

    def stop_sweep(self, finished=False):
        r = self.run
        if not r:
            return
        app = self.app
        self._release()
        app.stop_opmode()
        c = r["c"]
        if r["had"] is None:                           # back to the value it had before the sweep
            JC.clear_overrides([c.key])
        else:
            JC.set_override(c, r["had"])
        se = getattr(self, "search", None)
        if se is not None:
            se["rows"] += r["rows"]
            r["rows"] = list(se["rows"])
            nxt = self._next_round(c, se) if finished and se["round"] < se["rounds"] else None
            if nxt:
                se["round"] += 1
                self.run = None
                self.start_sweep(vals=nxt, keep_search=True)
                self.run["had"] = r["had"]
                return
            self.search = None
        app.load_opmodes()
        self.dirty = False
        self.results = r["rows"]
        self.result_title = f"{c.name} ({r['opmode']}):"
        self.run = None
        if self.results:
            path = self._save_report(c, r)
            app.status(("Sweep done" if finished else "Sweep stopped") + f": table saved in {path}", seconds=10)
        self.build()

    def _next_round(self, c, se):
        """Values between the best one and its neighbours (not tried yet), for the next search round."""
        done = sorted({v for v, m in se["rows"]})
        best = min(((v, m) for v, m in se["rows"] if "loss" in m), key=lambda q: q[1]["loss"], default=None)
        if best is None or len(done) < 2:
            return None
        i = done.index(best[0])
        lo = done[max(0, i - 1)]
        hi = done[min(len(done) - 1, i + 1)]
        cand = [(lo + best[0]) / 2, (best[0] + hi) / 2]
        if c.type in ("int", "long", "short", "byte"):
            cand = [int(round(v)) for v in cand]
        new = sorted({v for v in cand if all(abs(v - d) > 1e-9 for d in done)})
        return new or None

    def use_best(self):
        c = self.by_key(self.sw.get("key"))
        b = self.best()
        if c is None or b is None:
            return
        JC.set_override(c, b[0])
        self.dirty = True
        self.app.status(f"{c.name} = {_fmt(c, b[0])} (best loss). Press Apply in the list to use it.", seconds=10)
        self.build()

    def _release(self):
        b = self.app.bench
        for k in list(b.pressed):
            b.pressed[k] = False

    def tick(self):
        """Called every frame by the app: moves the sweep along."""
        r = self.run
        if not r:
            return
        app, w = self.app, self.app.world
        if app.paused:
            self._set_progress("the sweep waits: the simulator is paused (press P)")
            return
        ph = r["phase"]
        if ph == "compile":                            # show the message one frame, then build
            v = r["vals"][r["vi"]]
            rd = f"round {self.search['round']}/{self.search['rounds']}, " if getattr(self, "search", None) else ""
            r["msg"] = f"{rd}value {r['vi'] + 1}/{len(r['vals'])}: {_fmt(r['c'], v)}  building the code..."
            self._set_progress(r["msg"])
            r["phase"] = "compile2"
        elif ph == "compile2":
            v = r["vals"][r["vi"]]
            JC.set_override(r["c"], v)
            app.stop_opmode()
            app.load_opmodes()
            if app.error_text and not app.error_text.startswith("Note:"):
                r["rows"].append((v, {"result": "does not compile"}))
                self._next_value()
                return
            r["si"], r["cur"] = 0, []
            r["phase"] = "setup"
        elif ph == "setup":
            self._setup_run(r)
        elif ph == "init":
            if w.time - r["t0"] >= 0.4:
                app.start_opmode()
                r["t_start"] = w.time
                hold = HOLD.get(self.sw["hold"]) if r["kind"] == "teleop" else None
                if hold:
                    app.bench.pressed[hold] = True
                r["phase"] = "run"
        elif ph == "run":
            self._sample(r)
            secs = self.sw["secs"] if r["kind"] == "teleop" else G.AUTO_TIME
            if w.time - r["t_start"] >= secs:
                self._release()
                r["phase"] = "after"
                r["t_after"] = w.time
            elif app.runner is None or app.runner.state not in ("init", "running"):
                if r["kind"] == "auto" or app.error_text:
                    self._release()
                    r["phase"] = "after"
                    r["t_after"] = w.time
        elif ph == "after":                            # balls still flying get judged
            self._sample(r)
            if w.time - r["t_after"] >= 1.5:
                r["cur"].append(self._measure(r))
                app.stop_opmode()
                r["si"] += 1
                if r["si"] < len(r["spots"]):
                    r["phase"] = "setup"
                else:
                    r["rows"].append((r["vals"][r["vi"]], self._combine(r["cur"])))
                    self.results = r["rows"]
                    self._next_value()

    def _set_progress(self, text):
        if getattr(self, "progress", None) is not None and self.visible and self.view == "sweep":
            try:
                self.progress.text = text
            except Exception:
                pass

    def _next_value(self):
        r = self.run
        r["vi"] += 1
        if r["vi"] >= len(r["vals"]):
            self.stop_sweep(finished=True)
        else:
            r["phase"] = "compile"
            self.build()

    def _setup_run(self, r):
        app, w, rob = self.app, self.app.world, self.app.robot
        app.stop_opmode()
        w.reset_field()
        w.preload_robots()
        if r["kind"] == "teleop":
            x, y, th = self._spot(r["spots"][r["si"]])
            rob.set_pose(x, y, th)
        else:
            rob.reset_pose()
        rob.vx = rob.vy = rob.w = 0.0
        rob.power_up_sensors()
        if hasattr(app, "field_view"):
            app.field_view.sync_balls(force=True)
        app.new_report()
        app.error_text = ""
        r["aim"] = shot_tuner.aim_heading(w, rob, app._launcher()) if (r["kind"] == "teleop" and app._launcher()) else None
        r["m"] = {"turned": 0.0, "last_th": rob.th, "x0": rob.x, "y0": rob.y, "dist": 0.0,
                  "last_xy": (rob.x, rob.y), "tips0": len(w.hives[rob.alliance].tips)}
        sp = f" spot {r['si'] + 1}/{len(r['spots'])}" if r["kind"] == "teleop" else ""
        r["msg"] = f"value {r['vi'] + 1}/{len(r['vals'])}: {_fmt(r['c'], r['vals'][r['vi']])}{sp}  running..."
        self._set_progress(r["msg"])
        if app.init_opmode(r["kind"]) is None:
            self.stop_sweep()
            return
        r["t0"] = w.time
        r["phase"] = "init"

    def _spot(self, spot):
        """A robot pose near its HIVE's up cell, turned `off` degrees away from aiming at it."""
        app, w, rob = self.app, self.app.world, self.app.robot
        ang, dist, off = spot
        h = w.hives[rob.alliance]
        ox, oy, _ = shot_tuner.opening_center(w, rob)
        out = math.atan2(oy - 0.0, ox - h.cx) if abs(oy) > 1e-6 else (0.0 if ox > h.cx else math.pi)
        a = out + math.radians(ang)
        x = max(-60.0, min(60.0, ox + math.cos(a) * dist))
        y = max(-60.0, min(60.0, oy + math.sin(a) * dist))
        comp = app._launcher()
        th = shot_tuner.aim_heading(w, rob, comp, x, y) if comp else math.atan2(oy - y, ox - x)
        return x, y, G.wrap_angle(th + math.radians(off))

    def _sample(self, r):
        rob = self.app.robot
        m = r["m"]
        m["turned"] += abs(G.wrap_angle(rob.th - m["last_th"]))
        m["last_th"] = rob.th
        m["dist"] += math.hypot(rob.x - m["last_xy"][0], rob.y - m["last_xy"][1])
        m["last_xy"] = (rob.x, rob.y)

    def _measure(self, r):
        app, rob, w = self.app, self.app.robot, self.app.world
        shots = app.recorder.shots
        scored = sum(1 for s in shots if (s.get("result") or "").startswith("SCORED"))
        first = (shots[0]["t"] - r["t_start"]) if shots else None
        out = {"shots": len(shots), "scored": scored, "first": first, "turned": math.degrees(r["m"]["turned"]),
               "crash": bool(app.error_text and "crashed" in app.error_text),
               "tips": len(w.hives[rob.alliance].tips) - r["m"]["tips0"], "moved": r["m"]["dist"]}
        if r.get("aim") is not None:
            out["aim_err"] = abs(math.degrees(G.wrap_angle(rob.th - r["aim"])))
        misses = [float((s.get("closest") or {}).get("dist", 60.0)) for s in shots
                  if not (s.get("result") or "").startswith("SCORED")]
        out["miss_in"] = sum(misses) / len(misses) if misses else None
        L = LOSS
        loss = L["crash"] * out["crash"] + sum(L["miss"] + L["miss_per_in"] * d for d in misses)
        if r["kind"] == "teleop":
            loss += L["no_shot"] if not shots else L["first_s"] * first
            loss += L["turn_deg"] * max(0.0, out["turned"] - 60.0) + L["aim_deg"] * out.get("aim_err", 0.0)
        else:
            loss += L["scored"] * scored + L["tip"] * out["tips"]
        out["loss"] = loss
        col = int((rob.x + G.FIELD_HALF) // 24)
        row = int((rob.y + G.FIELD_HALF) // 24)
        out["tile"] = "ABCDEF"[max(0, min(5, col))] + str(max(0, min(5, row)) + 1)
        return out

    @staticmethod
    def _combine(runs):
        tot = {"shots": sum(x["shots"] for x in runs), "scored": sum(x["scored"] for x in runs),
               "crash": any(x["crash"] for x in runs), "tips": sum(x["tips"] for x in runs)}
        firsts = [x["first"] for x in runs if x["first"] is not None]
        tot["first"] = sum(firsts) / len(firsts) if firsts else None
        tot["turned"] = max(x["turned"] for x in runs)
        tot["spins"] = sum(1 for x in runs if x["turned"] > 270)
        errs = [x["aim_err"] for x in runs if "aim_err" in x]
        tot["aim_err"] = sum(errs) / len(errs) if errs else None
        tot["moved"] = runs[-1]["moved"]
        tot["tile"] = runs[-1]["tile"]
        tot["runs"] = len(runs)
        tot["loss"] = sum(x["loss"] for x in runs) / len(runs)
        miss = [x["miss_in"] for x in runs if x.get("miss_in") is not None]
        tot["miss_in"] = sum(miss) / len(miss) if miss else None
        return tot

    def _table(self):
        c = self.by_key(self.sw.get("key"))
        shoot = self.sw["test"] == SHOOT
        if shoot:
            head = f"  {'value':>7}  loss sc/sh miss 1st turn aim"
        else:
            head = f"  {'value':>7}  loss sc/sh tips moved end"
        best = self.best()
        lines = [head]
        for v, m in sorted(self.results, key=lambda q: q[0]):
            vs = _fmt(c, v) if c else f"{v:.4g}"
            mark = "*" if best is not None and v == best[0] else " "
            if "result" in m:
                lines.append(f"{mark} {vs:>7}  {m['result']}")
                continue
            crash = " CRASH" if m.get("crash") else ""
            miss = f"{m['miss_in']:.0f}" if m.get("miss_in") is not None else "-"
            if shoot:
                first = f"{m['first']:.1f}" if m["first"] is not None else "-"
                aim = f"{m['aim_err']:.0f}" if m.get("aim_err") is not None else "-"
                lines.append(f"{mark} {vs:>7} {m['loss']:5.1f} {m['scored']}/{m['shots']:<2} {miss:>4} {first:>3} "
                             f"{m['turned']:>4.0f} {aim:>3}{crash}")
            else:
                lines.append(f"{mark} {vs:>7} {m['loss']:5.1f} {m['scored']}/{m['shots']:<2} {m['tips']:>4} "
                             f"{m['moved']:>5.0f} {m['tile']}{crash}")
        if best is not None:
            lines.append(f"* best: {_fmt(c, best[0]) if c else best[0]} (loss {best[1]['loss']:.1f})")
        return "\n".join(lines[:16])

    def best(self):
        ok = [(v, m) for v, m in self.results if "loss" in m]
        return min(ok, key=lambda q: q[1]["loss"]) if ok else None

    def _save_report(self, c, r):
        folder = os.path.join(self.app.root_dir, "reports")
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(folder, f"sweep_{c.name}_{stamp}.md")
        shoot = r["kind"] == "teleop"
        lines = [f"# Sweep of {c.name}", "",
                 f"* Constant: `{c.cls}.{c.name}` in `{c.rel}` line {c.line} (in the file: `{c.expr}`)",
                 f"* OpMode: {r['opmode']}",
                 f"* Test: {'TeleOp at ' + str(len(r['spots'])) + ' spots near the HIVE, holding ' + self.sw['hold'] + ' for ' + str(int(self.sw['secs'])) + ' s each (robot turned 20-25 deg away from aiming)' if shoot else 'the autonomous from the start pose (30 s)'}",
                 f"* Camera tags: {getattr(self.app.robot_cam, 'mode', '?')} (Test bench > Camera)",
                 "* The Java files were not changed: the simulator compiled a copy with each value.", ""]
        ok = [(v, m) for v, m in r["rows"] if "loss" in m]
        best = min(ok, key=lambda q: q[1]["loss"]) if ok else None
        if best is not None:
            lines += [f"**Best value: {_fmt(c, best[0])}** (loss {best[1]['loss']:.1f}; in the file now: "
                      f"{_fmt(c, JC.edit_value(c))})", ""]
        if shoot:
            lines += ["| value | loss | scored / shots | missed by (in, avg) | first shot (s, avg) | most turned (deg) "
                      "| spun around | aim error at end (deg, avg) | crashed |",
                      "|---|---|---|---|---|---|---|---|---|"]
        else:
            lines += ["| value | loss | scored / shots | missed by (in, avg) | HIVE tips | drove (in) | ended on tile "
                      "| crashed |", "|---|---|---|---|---|---|---|---|"]
        for v, m in sorted(r["rows"], key=lambda q: q[0]):
            vs = f"**{_fmt(c, v)}**" if best is not None and v == best[0] else _fmt(c, v)
            if "result" in m:
                lines.append(f"| {vs} | {m['result']} |")
                continue
            miss = "-" if m.get("miss_in") is None else f"{m['miss_in']:.0f}"
            if shoot:
                first = "-" if m["first"] is None else f"{m['first']:.2f}"
                aim = "-" if m.get("aim_err") is None else f"{m['aim_err']:.1f}"
                lines.append(f"| {vs} | {m['loss']:.1f} | {m['scored']} / {m['shots']} | {miss} | {first} | "
                             f"{m['turned']:.0f} | {m['spins']}/{m['runs']} | {aim} | {'yes' if m['crash'] else 'no'} |")
            else:
                lines.append(f"| {vs} | {m['loss']:.1f} | {m['scored']} / {m['shots']} | {miss} | {m['tips']} | "
                             f"{m['moved']:.0f} | {m['tile']} | {'yes' if m['crash'] else 'no'} |")
        lines += ["", "**Loss** (lower = better): " + LOSS_TEXT[SHOOT if shoot else AUTO] + ". The weights are in "
                  "`LOSS` in `app/const_tab.py`.", "",
                  "\"spun around\": runs where the robot turned more than 270 deg in total. \"missed by\": how close the "
                  "missed shots came to the center of the HIVE opening."]
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        return os.path.relpath(path, self.app.root_dir)
