"""Main simulator application: modes (Sandbox / Match / Robot Editor), sim loop, input, HUD."""
import copy
import math
import os
import textwrap
import time as time_mod
import traceback

from ursina import (AmbientLight, DirectionalLight, Entity, Text, Vec3, camera, color, held_keys,
                    mouse, time, window)

from sim import geometry as G
from sim.hardware import Gamepad
from sim.code_import import _java_files as _java_names, import_folder, link_name, linked_source, resync_linked
from sim.match import Match
from sim.report import Recorder
from sim.java_bridge import load_java_opmodes, make_runner
from sim.opmode import load_opmodes
from sim.physics import to_local
from sim.robot import Robot, load_config
from sim.world import FREE, STAGED, World

from .camera_ctl import OrbitCamera, ground_point
from .editor import Editor
from .robot_view import RobotView
from .scene import FieldView
from .widgets import BTN, BTN_GO, BTN_ON, BTN_STOP, Cycle, Group, button, label, panel

DT = 1.0 / 120.0
SPEEDS = [0.25, 0.5, 1.0, 2.0, 4.0]
HELP = ("KEYBOARD = gamepad (Keys: GP1/GP2/Both, F2): W/A/S/D left stick  |  arrows right stick  |  K=A  L=B  J=X  I=Y  |  Q/E bumpers  |"
        "  Z/C triggers  |  T/G/F/H dpad  |  Enter=start  Backspace=back\n"
        "MOUSE: right-drag rotate camera, middle-drag (or shift+right) pan, wheel zoom  |  left-drag a robot or ball to"
        " move it (wheel = rotate robot)  |  1-5 cameras  |  P pause  |  Tab hide panels  |  F5 reload OpModes")


class Controller(Entity):
    def __init__(self, app):
        super().__init__()
        self.app = app

    def update(self):
        self.app.frame()

    def input(self, key):
        self.app.on_input(key)


class SimApp:
    def __init__(self, root_dir, config_path):
        self.root_dir = root_dir
        self.opmode_dir = os.path.join(root_dir, "opmodes")
        self.config_path = config_path
        window.color = color.rgb(0.09, 0.1, 0.12)
        DirectionalLight(shadows=False).look_at(Vec3(0.4, -1, 0.7))
        AmbientLight(color=color.rgba(0.55, 0.55, 0.6, 1))

        self.world = World()
        self.recorder = Recorder()             # run report: shots, misses, intakes, bumps, errors
        self.world.recorder = self.recorder
        self._rec_state = None
        cfg = load_config(config_path)
        self.robot = Robot(cfg, cfg.get("alliance", "red"))
        self.world.add_robot(self.robot)
        self.world.reset_field()
        self.match = Match(self.world)
        self.match.listeners.append(self.on_phase)

        self.field_view = FieldView(self.world)
        self.robot_views = [RobotView(self.robot)]
        self.cam = OrbitCamera()
        self.gamepad1, self.gamepad2 = Gamepad(), Gamepad()
        self.keys_target = "GP1"            # which gamepad the keyboard stands in for: GP1, GP2 or Both
        self.runner = None
        self.mode = "sandbox"
        self.paused = False
        self.speed = 1.0
        self.sim_rate, self.sim_cpu = 1.0, 0.0
        self._rate_real = self._rate_sim = self._rate_cpu = 0.0
        self.acc = 0.0
        self.show_sensors = False
        self.drag = None
        self.error_text = ""
        self.status_text, self.status_until = "", 0.0
        self.hud_timer = 0.0
        self.autos, self.teleops = [], []
        self.editor = Editor(self)
        self.controller = Controller(self)
        self.build_ui()
        self.load_opmodes()
        if self.robot_views[0].model_error:
            self.status(self.robot_views[0].model_error, error=True)

    # ================================================================== UI
    def build_ui(self):
        a = window.aspect_ratio
        X0 = -a / 2 + 0.01
        self.top = Group()
        t = self.top
        y = 0.495
        x = X0
        self.mode_btns = {}
        for m, txt in (("sandbox", "Sandbox"), ("match", "Match"), ("editor", "Robot Editor")):
            self.mode_btns[m] = button(t, txt, x, y, 0.12, on_click=lambda m=m: self.set_mode(m))
            x += 0.125
        x += 0.02
        button(t, "Reset Field", x, y, 0.11, on_click=self.reset_field)
        x += 0.115
        self.pause_btn = button(t, "Pause (P)", x, y, 0.1, on_click=self.toggle_pause)
        x += 0.105
        self.speed_cycle = Cycle(t, x, y, 0.1, [f"{s:g}x" for s in SPEEDS], "1x", self.set_speed, prefix="Speed ")
        x += 0.105
        self.sensor_btn = button(t, "Sensors: off", x, y, 0.11, on_click=self.toggle_sensors)
        x += 0.115
        self.cam_cycle = Cycle(t, x, y, 0.14, ["audience", "top", "red", "blue", "follow"], "audience",
                               self.set_camera, prefix="Cam: ")
        x += 0.145
        self.alliance_cycle = Cycle(t, x, y, 0.12, ["red", "blue"], self.robot.alliance, self.set_alliance,
                                    prefix="Robot: ")
        x += 0.125
        button(t, "Reset robot", x, y, 0.115, on_click=self.reset_robot)
        x += 0.12
        button(t, "+ Dummy robot", x, y, 0.135, on_click=self.add_dummy)
        x += 0.14
        self.keys_cycle = Cycle(t, x, y, 0.12, ["GP1", "GP2", "Both"], self.keys_target, self.set_keys_target,
                                prefix="Keys: ")
        x += 0.125
        button(t, "Report", x, y, 0.08, on_click=self.save_report, col=BTN_ON)

        # ---------------- left panel: opmodes + telemetry
        self.left = Group()
        g = self.left
        panel(g, X0, 0.455, 0.42, 0.82)
        x, y = X0 + 0.015, 0.445
        label(g, "OPMODES", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        button(g, "Reload (F5)", x + 0.27, y + 0.004, 0.11, on_click=self.load_opmodes)
        y -= 0.038
        button(g, "Upload files...", x, y, 0.19, 0.03, on_click=self.upload_code, col=BTN_ON, text_size=0.66)
        button(g, "Upload folder...", x + 0.2, y, 0.19, 0.03, on_click=self.upload_folder, col=BTN_ON, text_size=0.66)
        y -= 0.04
        label(g, "Autonomous", x, y, 0.7, color.rgb(0.8, 0.8, 0.8))
        y -= 0.025
        self.auto_cycle = Cycle(g, x, y, 0.39, [], None, lambda v: None)
        y -= 0.037
        self.auto_btns = [button(g, "INIT", x, y, 0.12, on_click=lambda: self.init_opmode("auto")),
                          button(g, "START", x + 0.135, y, 0.12, on_click=self.start_opmode, col=BTN_GO),
                          button(g, "STOP", x + 0.27, y, 0.12, on_click=self.stop_opmode, col=BTN_STOP)]
        y -= 0.045
        label(g, "TeleOp", x, y, 0.7, color.rgb(0.8, 0.8, 0.8))
        y -= 0.025
        self.tele_cycle = Cycle(g, x, y, 0.39, [], None, lambda v: None)
        y -= 0.037
        self.tele_btns = [button(g, "INIT", x, y, 0.12, on_click=lambda: self.init_opmode("teleop")),
                          button(g, "START", x + 0.135, y, 0.12, on_click=self.start_opmode, col=BTN_GO),
                          button(g, "STOP", x + 0.27, y, 0.12, on_click=self.stop_opmode, col=BTN_STOP)]
        y -= 0.045
        self.match_y = y
        self.match_btns = [button(g, "START MATCH", x, y, 0.19, 0.04, on_click=self.start_match, col=BTN_GO, text_size=0.85),
                           button(g, "ABORT", x + 0.2, y, 0.09, 0.04, on_click=self.abort_match, col=BTN_STOP),
                           button(g, "HP: auto", x + 0.295, y, 0.095, 0.04, on_click=self.toggle_hp)]
        self.hp_btn = self.match_btns[2]
        y -= 0.047
        self.start_btn = button(g, "Start: random", x, y, 0.19, 0.036, on_click=self.toggle_random_start)
        button(g, "New random start", x + 0.2, y, 0.19, 0.036, on_click=self.shuffle_start)
        y -= 0.05
        self.runner_text = label(g, "", x, y, 0.72, color.rgb(0.6, 1, 0.6))
        y -= 0.035
        label(g, "TELEMETRY", x, y, 0.85, color.rgb(1, 0.85, 0.3))
        y -= 0.03
        self.telemetry_text = label(g, "", x, y, 0.68, color.rgb(0.9, 0.95, 1))
        self.error_label = label(g, "", x, -0.24, 0.6, color.rgb(1, 0.45, 0.45))

        # ---------------- right panel: timer + score + events
        self.right = Group()
        g = self.right
        XR = a / 2 - 0.36
        panel(g, XR, 0.455, 0.35, 0.82)
        x, y = XR + 0.015, 0.445
        self.timer_text = label(g, "SANDBOX", x, y, 1.6, color.white)
        y -= 0.06
        self.score_red = label(g, "", x, y, 1.4, color.rgb(1, 0.35, 0.35))
        self.score_blue = label(g, "", x + 0.17, y, 1.4, color.rgb(0.45, 0.6, 1))
        y -= 0.055
        self.breakdown_red = label(g, "", x, y, 0.6, color.rgb(1, 0.75, 0.75))
        self.breakdown_blue = label(g, "", x + 0.17, y, 0.6, color.rgb(0.75, 0.82, 1))
        y -= 0.33
        label(g, "EVENTS", x, y, 0.85, color.rgb(1, 0.85, 0.3))
        y -= 0.03
        self.events_text = label(g, "", x, y, 0.6, color.rgb(0.85, 0.85, 0.85))

        self.help_text = Text(HELP, parent=camera.ui, position=(0, -0.448), origin=(0, 0), scale=0.62,
                              color=color.rgb(0.75, 0.75, 0.78))
        self.status_label = Text("", parent=camera.ui, position=(0, -0.395), origin=(0, 0), scale=0.85,
                                 color=color.rgb(1, 0.9, 0.4))
        self.set_mode("sandbox")

    def status(self, text, error=False, seconds=7.0):
        self.status_text = text
        self.status_label.text = text
        self.status_label.color = color.rgb(1, 0.45, 0.45) if error else color.rgb(1, 0.9, 0.4)
        self._status_ttl = seconds

    # ================================================================== modes
    def set_mode(self, m):
        if m == self.mode and getattr(self, "_mode_built", False):
            return
        self._mode_built = True
        if self.mode == "editor" and m != "editor":
            self.editor.close()
            self.robot.reset_hardware()
        if m != "sandbox" or self.mode == "match":
            self.stop_opmode()
            if self.match.running:
                self.match.abort()
        self.mode = m
        for k, b in self.mode_btns.items():
            b.color = BTN_ON if k == m else BTN
        editor = m == "editor"
        self.panels_hidden = False
        self.left.show(not editor)
        self.right.show(not editor)
        self.help_text.enabled = not editor
        for b in self.auto_btns + self.tele_btns:
            b.enabled = m == "sandbox"
        for b in self.match_btns:
            b.enabled = m == "match"
        if editor:
            self.editor.open()
        elif m == "match":
            self.status("Pick your AUTO and TELEOP, then press START MATCH. (Robot starts at its start pose.)")
        self.timer_text.text = {"sandbox": "SANDBOX", "match": "MATCH READY", "editor": ""}[m]

    # ================================================================== opmodes
    # (folder uploads live in opmodes/<name>/ and are re-copied from the original folder on every Reload)
    def load_opmodes(self):
        sync_note = ""
        try:                                   # uploaded folders: copy the newest code from the originals
            updated, notes = resync_linked(self.opmode_dir)
            if updated:
                sync_note = "Updated from your folder: " + ", ".join(f"{n} ({k} files)" for n, k in updated) + ". "
            if notes:
                sync_note += " ".join(notes) + " "
        except Exception:
            sync_note = "Could not update uploaded folders: " + traceback.format_exc(limit=1) + " "
        try:
            self.autos, self.teleops, errors = load_opmodes(self.opmode_dir)
        except Exception:
            self.autos, self.teleops, errors = [], [], [traceback.format_exc()]
        try:                                   # the team's Java OpModes (compiled with javac)
            j_autos, j_teles, j_errors = load_java_opmodes(self.opmode_dir)
        except Exception:
            j_autos, j_teles, j_errors = [], [], ["Java: " + traceback.format_exc()]
        self.autos += j_autos
        self.teleops += j_teles
        errors += j_errors
        cur_a, cur_t = self.auto_cycle.value, self.tele_cycle.value
        self.auto_cycle.set_options(["(none)"] + [c._opmode_name for c in self.autos], cur_a or
                                    (self.autos[0]._opmode_name if self.autos else None))
        self.tele_cycle.set_options(["(none)"] + [c._opmode_name for c in self.teleops], cur_t or
                                    (self.teleops[0]._opmode_name if self.teleops else None))
        notes = [e for e in errors if e.startswith("Java: skipped")]
        errors = [e for e in errors if not e.startswith("Java: skipped")]
        if errors:
            e = errors[0]
            self.error_text = "Error loading OpModes:\n" + (e[:900] if e.startswith("Java") or e.startswith("Found")
                                                             else e[-600:])
            self.status("An OpMode file has an error - see the left panel", error=True)
        else:
            # files that only build on the robot (Android-only code, ...) are a note, not an error
            self.error_text = ("Note: " + notes[0][len("Java: "):])[:900] if notes else ""
            self.status(sync_note + f"Loaded {len(self.autos)} autonomous and {len(self.teleops)} teleop OpModes from /opmodes")

    def upload_folder(self):
        """Import a whole code folder (FTC project, TeamCode, or a folder of .java files) into opmodes/<name>/.
        It stays linked: Reload (F5) copies your latest edits from the original folder."""
        from . import dialogs
        folder = dialogs.choose_folder("Choose your robot code folder (the FTC project, TeamCode, or any folder "
                                       "with .java files)")
        if not folder:
            return
        name = link_name(folder)
        dest = os.path.join(self.opmode_dir, name)
        if os.path.isdir(dest):
            prev = linked_source(dest)
            same = prev and os.path.normcase(os.path.abspath(prev)) == os.path.normcase(os.path.abspath(folder))
            if not same and not dialogs.ask_yes_no(
                    "Replace folder?", f"opmodes/{name} already exists"
                    + (f" (uploaded from {prev})" if prev else "") + ". Replace it with this folder?"):
                return
        try:
            dest, n = import_folder(folder, self.opmode_dir, name)
        except (OSError, ValueError) as ex:
            self.status(f"Could not upload the folder: {ex}", error=True)
            return
        before = {c._opmode_name for c in self.autos + self.teleops}
        self.load_opmodes()
        mine = {os.path.basename(p) for p in _java_names(dest)}
        new_autos = [c for c in self.autos if c._opmode_file in mine]
        new_teles = [c for c in self.teleops if c._opmode_file in mine]
        if new_autos:
            self.auto_cycle.set_options(self.auto_cycle.options, new_autos[0]._opmode_name)
        if new_teles:
            self.tele_cycle.set_options(self.tele_cycle.options, new_teles[0]._opmode_name)
        found = len(new_autos) + len(new_teles)
        msg = (f"Uploaded {n} Java files from {os.path.basename(folder)} to opmodes/{name}: {found} OpModes "
               f"({len(new_autos)} auto, {len(new_teles)} teleop). Reload (F5) picks up your edits.")
        if self.error_text.startswith("Note:"):
            msg += " Some files only build on the robot and were skipped - see the left panel."
        if found or not self.error_text or self.error_text.startswith("Note:"):
            self.status(msg, error=not found)

    def upload_code(self):
        """Copy the team's OpMode files (.py or .java) into /opmodes, load them and select them."""
        import shutil
        from . import dialogs
        paths = dialogs.open_files("Choose your OpMode files (.java or .py) - select helper classes too",
                                   [("OpModes", "*.java *.py"), ("Java OpModes", "*.java"),
                                    ("Python OpModes", "*.py"), ("All files", "*.*")])
        if not paths:
            return
        skipped = [p for p in paths if not p.lower().endswith((".py", ".java"))]
        paths = [p for p in paths if p.lower().endswith((".py", ".java"))]
        if not paths:
            self.status("Pick .java or .py OpMode files.", error=True)
            return
        copied = []
        for src in paths:
            name = os.path.basename(src)
            dst = os.path.join(self.opmode_dir, name)
            if os.path.abspath(src) == os.path.abspath(dst):
                copied.append(name)
                continue
            if os.path.exists(dst) and not dialogs.ask_yes_no(
                    "Replace file?", f"opmodes/{name} already exists. Replace it with the new one?"):
                continue
            try:
                shutil.copy2(src, dst)
                copied.append(name)
            except OSError as ex:
                self.status(f"Could not copy {name}: {ex}", error=True)
                return
        if not copied:
            return
        self.load_opmodes()
        new_autos = [c for c in self.autos if c._opmode_file in copied]
        new_teles = [c for c in self.teleops if c._opmode_file in copied]
        if new_autos:
            self.auto_cycle.set_options(self.auto_cycle.options, new_autos[0]._opmode_name)
        if new_teles:
            self.tele_cycle.set_options(self.tele_cycle.options, new_teles[0]._opmode_name)
        if self.error_text:
            return                      # load_opmodes already shows the error (e.g. javac errors)
        found = len(new_autos) + len(new_teles)
        if found:
            names = ", ".join(c._opmode_name for c in new_autos + new_teles)
            self.status(f"Uploaded {len(copied)} file(s): {names}" +
                        (f" ({len(skipped)} other file(s) skipped)" if skipped else ""))
        else:
            self.status(f"Uploaded {', '.join(copied)} - no @Autonomous / @TeleOp class found in it "
                        "(fine if it is a helper file).", error=not found, seconds=10)

    def _cls(self, kind):
        name = (self.auto_cycle if kind == "auto" else self.tele_cycle).value
        pool = self.autos if kind == "auto" else self.teleops
        for c in pool:
            if c._opmode_name == name:
                return c
        return None

    def _on_error(self, runner, tb):
        self.recorder.error(self.world, f"{runner.name} crashed:\n{tb}")
        last = tb.strip().splitlines()
        if getattr(runner.cls, "_java", False):
            # Java: exception first, then the frames from the team's own code
            keep = [ln for ln in last if not ln.strip().startswith(("at ftcsim.", "at java.", "at jdk."))]
            self.error_text = f"{runner.name} crashed:\n" + "\n".join(keep[:7])
        else:
            self.error_text = f"{runner.name} crashed:\n" + "\n".join(last[-6:])

    def init_opmode(self, kind):
        cls = self._cls(kind)
        self.stop_opmode()
        if cls is None:
            self.status(f"No {kind} OpMode selected")
            return None
        self.error_text = ""
        if not self.match.running:
            self.new_report()                 # each sandbox run gets its own report; a match keeps one
        self.recorder.opmode_started(self.world, cls._opmode_name, kind, getattr(cls, "_opmode_file", ""))
        self._rec_state = "init"
        limit = G.AUTO_TIME if (kind == "auto" and self.mode == "sandbox") else None
        self.runner = make_runner(self.world, self.robot, cls, self.gamepad1, self.gamepad2,
                                   on_error=self._on_error, time_limit=limit)
        if kind == "auto" and getattr(cls, "_preselect_teleop", ""):
            if cls._preselect_teleop in self.tele_cycle.options:
                self.tele_cycle.set_options(self.tele_cycle.options, cls._preselect_teleop)
        return self.runner

    def start_opmode(self):
        if self.runner is None or self.runner.state != "init":
            self.status("Press INIT first")
            return
        self.runner.start()
        self.paused = False
        self.pause_btn.text = "Pause (P)"

    def stop_opmode(self):
        if self.runner:
            self.runner.stop()

    # ================================================================== match
    def start_match(self):
        self.stop_opmode()
        self.paused = False
        self.match.start()             # resets the field and robots
        self.new_report()
        for r in self.world.robots:
            r.reset_hardware()
        self.field_view.sync_balls(force=True)
        if self._cls("auto"):
            self.init_opmode("auto")
            for _ in range(3):
                self.runner.tick()
            self.runner.start()
        self.world.log("MATCH STARTED - AUTO")

    def abort_match(self):
        self.stop_opmode()
        self.match.abort()
        self.timer_text.text = "MATCH READY"

    def on_phase(self, phase):
        if phase == "transition":
            self.stop_opmode()
            if self._cls("teleop"):
                self.init_opmode("teleop")
        elif phase == "teleop":
            if self.runner and self.runner.state == "init":
                self.runner.start()
        elif phase in ("settle", "idle"):
            self.stop_opmode()
        elif phase == "done":
            self.save_report(auto=True)

    def toggle_random_start(self):
        self.match.random_start = not self.match.random_start
        self.start_btn.text = "Start: random" if self.match.random_start else "Start: fixed"
        self.status("START MATCH puts the robots at a random spot on a wall of their side, facing the middle"
                    if self.match.random_start else "START MATCH uses each robot's normal start position")

    def shuffle_start(self):
        """Move the robots to a new random legal start now (to try an autonomous from different spots)."""
        if self.match.running:
            self.status("Not during a match")
            return
        self.stop_opmode()
        ok = self.world.random_start()
        self.field_view.sync_balls(force=True)
        r = self.robot
        self.status(f"New start: ({r.x:.0f}, {r.y:.0f}) in, facing {math.degrees(r.th):.0f} deg"
                    + ("" if ok else " - no free spot for some robots"))

    def toggle_hp(self):
        self.match.auto_human_player = not self.match.auto_human_player
        self.hp_btn.text = "HP: auto" if self.match.auto_human_player else "HP: N key"

    # ================================================================== top bar actions
    def reset_field(self):
        self.stop_opmode()
        if self.match.running:
            self.match.abort()
        self.world.reset_field()
        self.field_view.sync_balls(force=True)
        self.new_report()
        self.status("Field reset")

    def reset_robot(self):
        self.robot.reset_pose()
        self.world.preload_robots()
        self.field_view.sync_balls(force=True)

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.text = "Resume (P)" if self.paused else "Pause (P)"

    def set_speed(self, v):
        self.speed = float(v.rstrip("x"))

    def toggle_sensors(self):
        self.show_sensors = not self.show_sensors
        self.sensor_btn.text = "Sensors: " + ("on" if self.show_sensors else "off")
        for v in self.robot_views:
            v.set_markers_visible(self.show_sensors)
            if not self.show_sensors:
                v.sensor_beams(self.world, False)

    def set_camera(self, v):
        if v == "follow":
            self.cam.follow = self.robot
            self.cam.dist, self.cam.pitch = 90, 35
        else:
            self.cam.preset(v)

    def set_alliance(self, v):
        if v != self.robot.alliance and self.robot.cfg.get("start_pose"):
            sp = self.robot.cfg["start_pose"]       # mirror a custom start pose to the other side
            sp.update(x=-sp["x"], y=-sp["y"], heading=(sp["heading"] + 360) % 360 - 180)
        self.robot.alliance = v
        self.robot.cfg["alliance"] = v
        self.robot.reset_pose()
        self.world.preload_robots()
        self.robot_views[0].rebuild()
        self.field_view.sync_balls(force=True)

    def add_dummy(self):
        cfg = copy.deepcopy(self.robot.cfg)
        cfg["model"]["file"] = "" if not cfg["model"].get("file") else cfg["model"]["file"]
        other = "blue" if self.robot.alliance == "red" else "red"
        r = Robot(cfg, other)
        n = sum(1 for x in self.world.robots if x.dummy)
        sx, sy, sh = G.DEFAULT_START[other]
        cfg["start_pose"] = {"x": sx, "y": sy + (n % 3) * 22 * (1 if sy < 0 else -1), "heading": sh}
        r.dummy = True
        r.reset_pose()
        self.world.add_robot(r)
        v = RobotView(r)
        self.robot_views.append(v)
        self.status("Dummy robot added (it doesn't drive - drag it around as an obstacle / defender)")

    def load_robot_config(self, path):
        cfg = load_config(path)
        self.config_path = path
        self.robot.alliance = cfg.get("alliance", "red")
        self.robot.apply_config(cfg)
        self.robot.reset_pose()
        self.world.preload_robots()
        self.robot_views[0].rebuild()
        self.robot_views[0].set_markers_visible(self.mode == "editor" or self.show_sensors)
        self.alliance_cycle.set_options(["red", "blue"], self.robot.alliance)
        self.status(f"Loaded robot config {os.path.basename(path)}")

    # ================================================================== input
    def typing(self):
        return False

    def over_ui(self):
        e = mouse.hovered_entity
        return e is not None and e.has_ancestor(camera.ui)

    def on_input(self, key):
        if self.typing():
            return
        if self.mode == "editor":
            self.editor.input(key)
        if key in ("scroll up", "scroll down"):
            if self.drag and self.drag[0] == "robot":
                r = self.drag[1]
                r.th = G.wrap_angle(r.th + math.radians(15 if key == "scroll up" else -15))
            elif not self.over_ui():
                self.cam.zoom(1 if key == "scroll up" else -1)
        elif key == "left mouse down" and not self.over_ui():
            if self.mode == "editor":
                self.editor.click()
            else:
                self.begin_drag()
        elif key == "left mouse up":
            self.end_drag()
        elif key in ("1", "2", "3", "4", "5") and self.mode != "editor":
            v = ["audience", "top", "red", "blue", "follow"][int(key) - 1]
            self.cam_cycle.set_options(self.cam_cycle.options, v)
            self.set_camera(v)
        elif key == "p" and self.mode != "editor":
            self.toggle_pause()
        elif key == "tab" and self.mode != "editor":
            self.panels_hidden = not getattr(self, "panels_hidden", False)
            self.left.show(not self.panels_hidden)
            self.right.show(not self.panels_hidden)
            for b in self.auto_btns + self.tele_btns:
                b.enabled = self.mode == "sandbox" and not self.panels_hidden
            for b in self.match_btns:
                b.enabled = self.mode == "match" and not self.panels_hidden
        elif key == "f5":
            self.load_opmodes()
        elif key == "f2":
            self.keys_cycle.next()
        elif key == "n" and self.mode == "match" and self.match.phase == "teleop":
            al = self.robot.alliance
            allowed = 5 if self.match.endgame() else self.match.unlocked[al]
            if self.match.entered[al] < allowed and self.world.enter_nectar(al):
                self.match.entered[al] += 1
            else:
                self.status("No NECTAR available yet (tip your HIVE to unlock one)")

    # ---------------- dragging robots and balls
    def begin_drag(self):
        if self.match.running:
            self.status("Can't move things during a match (abort it or use Sandbox)")
            return
        p = ground_point()
        if p is None:
            return
        px, py = p
        for r in reversed(self.world.robots):
            lx, ly = to_local(px, py, r.x, r.y, r.th)
            if abs(lx) <= r.hl + 1 and abs(ly) <= r.hw + 1:
                self.drag = ("robot", r, r.x - px, r.y - py)
                return
        w = self.world
        best, bd = None, 3.5
        for b in range(w.n):
            if w.state[b] not in (FREE, STAGED):
                continue
            d = math.hypot(w.pos[b][0] - px, w.pos[b][1] - py)
            if d < bd:
                best, bd = b, d
        if best is not None:
            if w.state[best] == STAGED:
                for al in w.staged:
                    if best in w.staged[al]:
                        w.staged[al].remove(best)
                w.state[best] = FREE
            self.drag = ("ball", best)

    def update_drag(self):
        if not self.drag:
            return
        if not mouse.left:
            self.end_drag()
            return
        p = ground_point()
        if p is None:
            return
        if self.drag[0] == "robot":
            _, r, ox, oy = self.drag
            lim = G.FIELD_HALF + 40
            r.set_pose(max(-lim, min(lim, p[0] + ox)), max(-lim, min(lim, p[1] + oy)))
            self.world._robot_collisions(r)
        else:
            b = self.drag[1]
            w = self.world
            w.pos[b] = [p[0], p[1], w.radius[b]]
            w.vel[b] = 0

    def end_drag(self):
        if self.drag and self.drag[0] == "robot":
            r = self.drag[1]
            r.vx = r.vy = r.w = 0.0
            r.odo_origin = (r.x, r.y, r.th)
            if r.dummy:
                r.cfg["start_pose"] = {"x": r.x, "y": r.y, "heading": math.degrees(r.th)}
        self.drag = None

    # ---------------- gamepad
    def read_gamepad(self):
        """gamepad1 = USB controller 1, gamepad2 = USB controller 2. The keyboard stands in for gamepad 1,
        gamepad 2 or both (the "Keys:" button / F2), so one person can test a two-driver TeleOp."""
        hk = held_keys
        kb = self.mode != "editor" and not self.typing()
        k = (lambda name: hk[name] if kb else 0)
        keys_axes = {
            "left_stick_x": k("d") - k("a"), "left_stick_y": k("s") - k("w"),
            "right_stick_x": k("right arrow") - k("left arrow"), "right_stick_y": k("down arrow") - k("up arrow"),
            "left_trigger": k("z"), "right_trigger": k("c"),
        }
        keys_btn = {
            "a": k("k"), "b": k("l"), "x": k("j"), "y": k("i"), "left_bumper": k("q"), "right_bumper": k("e"),
            "dpad_up": k("t"), "dpad_down": k("g"), "dpad_left": k("f"), "dpad_right": k("h"),
            "start": k("enter"), "back": k("backspace"), "left_stick_button": 0, "right_stick_button": 0,
        }
        target = self.keys_target
        for gp, prefix, use_keys in ((self.gamepad1, "gamepad", target in ("GP1", "Both")),
                                     (self.gamepad2, "gamepad_1", target in ("GP2", "Both"))):
            p = (lambda name, prefix=prefix: hk[f"{prefix} {name}"])
            axes = {
                "left_stick_x": p("left stick x"), "left_stick_y": -p("left stick y"),
                "right_stick_x": p("right stick x"), "right_stick_y": -p("right stick y"),
                "left_trigger": p("left trigger"), "right_trigger": p("right trigger"),
            }
            btn = {
                "a": p("a"), "b": p("b"), "x": p("x"), "y": p("y"),
                "left_bumper": p("left shoulder"), "right_bumper": p("right shoulder"),
                "dpad_up": p("dpad up"), "dpad_down": p("dpad down"), "dpad_left": p("dpad left"),
                "dpad_right": p("dpad right"), "start": p("start"), "back": p("back"),
                "left_stick_button": p("left stick"), "right_stick_button": p("right stick"),
            }
            if use_keys:
                for a_, v in keys_axes.items():
                    if v:
                        axes[a_] = v if not a_.endswith("trigger") else max(v, axes[a_])
                for b_, v in keys_btn.items():
                    btn[b_] = btn[b_] or v
            for a_ in axes:                    # small dead-zone like the real driver station
                if abs(axes[a_]) < 0.05:
                    axes[a_] = 0.0
            gp._set(axes, btn)

    def set_keys_target(self, v):
        self.keys_target = v
        from ursina import input_handler
        n = len(getattr(input_handler, "gamepads", []) or [])
        who = {"GP1": "gamepad 1", "GP2": "gamepad 2", "Both": "gamepad 1 AND gamepad 2"}[v]
        self.status(f"Keyboard now controls {who}. USB controllers connected: {n} "
                    f"(the 1st is gamepad 1, the 2nd is gamepad 2). F2 switches.")

    # ================================================================== frame
    def frame(self):
        over_ui = self.over_ui()
        self.cam.enabled_input = not self.drag
        self.cam.update(over_ui)
        self.update_drag()
        if self.mode != "editor" and not self.paused:
            self.read_gamepad()
            # catch up on slow frames (down to ~4 FPS) so the simulated clock keeps real time;
            # only longer hiccups (loading a file, a dialog) are skipped
            frame_dt = min(time.dt, 0.25)
            self.acc += frame_dt * self.speed
            steps = 0
            max_steps = int(0.25 / DT * self.speed) + 2
            t_wall = time_mod.perf_counter()
            while self.acc >= DT and steps < max_steps:
                self.acc -= DT
                steps += 1
                if self.runner:
                    self.runner.tick()
                self.world.step(DT)
                self.match.step(DT)
            if steps == max_steps:
                self.acc = 0.0
            if steps == 0:
                self.world._sync_contained()     # held balls follow a dragged robot between physics steps
            # how fast the simulation really runs (simulated s per real s), for the "slow" warning
            self._rate_real += time.dt
            self._rate_sim += steps * DT / max(self.speed, 1e-6)
            self._rate_cpu += time_mod.perf_counter() - t_wall
            if self._rate_real >= 1.0:
                self.sim_rate = self._rate_sim / self._rate_real
                self.sim_cpu = self._rate_cpu / self._rate_real
                self._rate_real = self._rate_sim = self._rate_cpu = 0.0
        else:
            self.world._sync_contained()         # paused / editor: keep held balls inside the robot
        # visuals
        self.field_view.sync()
        for v in self.robot_views:
            lbl = "dummy" if v.robot.dummy else ""
            v.sync(lbl)
            if self.show_sensors and self.mode != "editor":
                v.sensor_beams(self.world, True)
        self.hud_timer -= time.dt
        if self.hud_timer <= 0:
            self.hud_timer = 0.1
            self.update_hud()

    # ================================================================== reports
    def new_report(self):
        """Start a fresh run report."""
        self.recorder.clear()
        self._rec_state = None

    def _report_info(self):
        r = self.robot
        code = ""
        files = {run.get("file") for run in self.recorder.runs if run.get("file")}
        for name in sorted(os.listdir(self.opmode_dir)) if os.path.isdir(self.opmode_dir) else []:
            sub = os.path.join(self.opmode_dir, name)
            src = linked_source(sub) if os.path.isdir(sub) else None   # an uploaded, linked code folder
            if src and any(f in files for _, _, fs in os.walk(sub) for f in fs):
                code = src
        info = dict(mode=self.mode, robot_name=r.cfg.get("name"), robot_file=os.path.basename(self.config_path),
                    alliance=r.alliance, code_folder=code or os.path.basename(self.opmode_dir),
                    robot_config={k: r.cfg.get(k) for k in ("size", "drive", "components", "motor_settings",
                                                           "servo_settings")})
        if self.match.phase != "idle":
            try:
                sc = self.match.score()
                info["match_phase"] = self.match.phase
                info["score"] = {al: {"total": v.get("total"), "items": v.get("items")} for al, v in sc.items()}
            except Exception:
                pass
        return info

    def save_report(self, auto=False):
        """Write reports/report_<time>.md (+ .json) and copy the Markdown to the clipboard."""
        from . import dialogs
        rec = self.recorder
        if self.runner:
            rec.snapshot_telemetry(self.world, self.runner.telemetry.lines)
        rec.set_info(**self._report_info())
        folder = os.path.join(os.path.dirname(self.opmode_dir), "reports")
        try:
            md, js = rec.write(folder, self.world)
        except OSError as ex:
            self.status(f"Could not write the report: {ex}", error=True)
            return None
        copied = False
        try:
            with open(md, encoding="utf-8") as f:
                copied = dialogs.copy_text(f.read())
        except Exception:
            copied = False
        n = len(rec.shots)
        self.status(("Match over - " if auto else "") + f"Report saved: reports/{os.path.basename(md)} "
                    f"({n} shot{'s' if n != 1 else ''})" + (" and copied - paste it into an AI chat with your code."
                                                           if copied else "."), seconds=12)
        return md

    def update_hud(self):
        ttl = getattr(self, "_status_ttl", 0)
        if ttl > 0:
            self._status_ttl = ttl - 0.1
            if self._status_ttl <= 0:
                self.status_label.text = ""
        if self.runner:                        # report: telemetry + OpMode state changes
            self.recorder.snapshot_telemetry(self.world, self.runner.telemetry.lines)
            st = self.runner.state
            if st != self._rec_state:
                if st == "running":
                    self.recorder.opmode_running(self.world)
                elif st in ("stopped", "finished"):
                    self.recorder.opmode_ended(self.world, st)
                self._rec_state = st
        if self.mode == "editor":
            return
        # timer
        m = self.match
        if self.mode == "match":
            if m.phase == "idle":
                txt = "MATCH READY"
            elif m.phase == "done":
                txt = "FINAL"
            elif m.phase == "settle":
                txt = "0:00"
            else:
                tl = max(0.0, m.time_left())
                name = {"auto": "AUTO", "transition": "TRANSITION", "teleop": "TELEOP"}[m.phase]
                txt = f"{name} {int(tl // 60)}:{int(tl % 60):02d}"
                if m.endgame():
                    txt += "  END"
        else:
            txt = "SANDBOX" + ("  (paused)" if self.paused else "")
        if not self.paused and self.sim_rate < 0.9:
            txt += f"  SLOW {self.sim_rate:.1f}x"     # the computer can't keep up with real time
        self.timer_text.text = txt
        s = m.score()
        self.score_red.text = f"RED {s['red']['total']}"
        self.score_blue.text = f"BLUE {s['blue']['total']}"
        for al, lbl in (("red", self.breakdown_red), ("blue", self.breakdown_blue)):
            items = s[al]["items"]
            lines = [f"{k}: {v}" for k, v in items.items() if v or k.startswith("HIVE")]
            lines.append(f"tips: {s[al]['tips']}")
            if s[al]["rp"]:
                lines.append("RP: " + ", ".join(s[al]["rp"]))
            if self.mode == "match" and m.running:
                lines.append(f"NECTAR left: {len(self.world.staged[al])}")
            lbl.text = "\n".join(lines)
        # runner
        r = self.runner
        if r:
            t = (self.world.time - r.start_time) if r.start_time is not None else 0.0
            st = {"init": "INIT (press START)", "running": f"RUNNING {t:5.1f}s", "stopped": "STOPPED",
                  "finished": "FINISHED"}[r.state]
            self.runner_text.text = f"{r.name}: {st}"
            self.telemetry_text.text = "\n".join(r.telemetry.lines[-16:])
        else:
            self.runner_text.text = "No OpMode running"
            self.telemetry_text.text = ""
        self.error_label.text = self.error_text
        self.error_label.color = (color.rgb(1, 0.85, 0.4) if self.error_text.startswith("Note:")
                                  else color.rgb(1, 0.45, 0.45))
        lines = []
        for t, e in self.world.events[-9:]:          # wrap long events (fouls) to the panel width
            parts = textwrap.wrap(e, 38) or [""]
            lines.append(f"{t:5.1f}s  {parts[0]}")
            lines.extend("        " + p for p in parts[1:])
        self.events_text.text = "\n".join(lines[-12:])
