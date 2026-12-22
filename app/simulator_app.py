"""Main simulator application: modes (Sandbox / Match / Robot Editor), sim loop, input, HUD."""
import copy
import math
import os
import re
import textwrap
import time as time_mod
import traceback

from ursina import (AmbientLight, DirectionalLight, Entity, Text, Vec3, camera, color, held_keys,
                    mouse, time, window)
from ursina.prefabs.slider import Slider

from sim import geometry as G
from sim.hardware import Gamepad
from sim.code_import import _java_files as _java_names, import_folder, link_name, linked_source, resync_linked
from sim.match import Match
from sim import shot_tuner
from sim import overlay_data
from sim.replay import EXT as REPLAY_EXT, ReplayRecorder
from sim.report import Recorder
from sim.java_bridge import load_java_opmodes, make_runner
from sim.opmode import load_opmodes
from sim.physics import to_local
from sim.robot import Robot, load_config
from sim.world import FREE, STAGED, World

from .overlay import COLS, Overlay
from .const_tab import ConstTab
from . import keys as keymap
from .keys import KeyReader
from .keys_tab import KeysTab
from .plugins import PluginManager
from .robot_camera import RobotCamera
from .test_bench import TestBench
from .camera_ctl import OrbitCamera, ground_point
from .editor import Editor
from .robot_view import RobotView
from .scene import FieldView, share_camera_position
from .widgets import (BTN, BTN_GO, BTN_ON, BTN_STOP, UI_ASPECT, Choice, Cycle, Group, MenuBar, Stub, button,
                      fit_ui, label, panel, tick_tooltips, ui_root)

DT = 1.0 / 120.0
TARGET_FPS = 32          # the physics gets what is left of a 1/32 s frame after drawing (slow motion if too little)
LOOP_EVERY = 2           # OpMode loop runs every 2nd physics step: 60 Hz
SPEEDS = [0.25, 0.5, 1.0, 2.0, 4.0]
# one short line at the bottom; everything else is in the Help panel (F1)
HELP = ("F1 = help   |   hold Ctrl over a button = what it does   |   W/A/S/D drive   |   arrows turn   |   "
        "P pause   |   Tab hide panels   |   right-drag turn the view, wheel zoom")

# Help panel (F1), one block per topic: (title, lines)
HELP_SECTIONS = [
    ("RUN YOUR CODE", [
        "1. Left panel: click the OpMode name to pick one (Autonomous or TeleOp).",
        "2. Press INIT, then START. STOP ends it.",
        "3. Changed your code? Press Reload (F5). New files: Upload files / folder.",
        "Messages from your code show under TELEMETRY.",
    ]),
    ("DRIVE WITH THE KEYBOARD (it acts as a gamepad)", [
        "W / A / S / D  = left stick (drive)        arrows = right stick (turn)",
        "K = A    L = B    J = X    I = Y           Q / E = bumpers    Z / C = triggers",
        "T / G / F / H = dpad                         Enter = start    Backspace = back",
        "Keys: GP1 / GP2 / Both (top bar, or F2) = which gamepad the keyboard is.",
        "Change any key in the Keys tab (right side).",
    ]),
    ("MOUSE", [
        "Right-drag = turn the view     middle-drag (or Shift + right-drag) = move it     wheel = zoom",
        "Left-drag a robot or ball = move it     wheel while dragging a robot = rotate it",
    ]),
    ("SHORTCUTS", [
        "1-5 = camera views     P = pause     Tab = hide the panels     F5 = reload OpModes",
        "N = enter NECTAR (match, human player on 'N key')     F1 = this help",
        "Keys act strange? F3 switches how keys are read, F4 shows what arrives.",
    ]),
]
INIT_TIP = "Load the OpMode and run its init part (like pressing INIT on the Driver Station)."
START_TIP = "Start the OpMode after INIT (the play button on the Driver Station)."
STOP_TIP = "Stop the running OpMode."


def set_text(t, txt):
    """Ursina rebuilds every letter of a Text on each assignment: skip it when nothing changed."""
    if getattr(t, "raw_text", None) != txt:
        t.text = txt


class Controller(Entity):
    def __init__(self, app):
        super().__init__()
        self.app = app

    def update(self):
        self.app.frame()

    def input(self, key):
        self.app.on_input(key)


OV_ITEMS = [("distance", "Distance sensor beams"), ("camera", "Camera view (what it covers)"),
            ("tags", "AprilTags the code sees"), ("touch", "Touch sensors pressed"),
            ("wheels", "Wheel push + slip (red = slipping)"), ("velocity", "Robot speed arrow"),
            ("imu", "IMU heading vs the real heading"), ("power", "Battery voltage + motor current"),
            ("shot", "Where a ball would fly now"), ("grid", "Field tiles A1 .. F6"),
            ("trail", "Path trail")]
OV_SWATCH = {"distance": overlay_data.BEAM, "camera": overlay_data.CAM, "tags": overlay_data.TAG,
             "touch": overlay_data.TOUCH, "wheels": overlay_data.WHEEL, "velocity": overlay_data.VEL,
             "imu": overlay_data.IMU_C, "power": overlay_data.POWER, "shot": overlay_data.SHOT,
             "grid": overlay_data.GRID}


def _settings_file(root):
    return os.path.join(root, "tuning", "settings.json")


def last_robot(root):
    """The robot file used last on this computer (None: never chosen, or it is gone)."""
    import json
    try:
        with open(_settings_file(root), encoding="utf-8") as f:
            p = json.load(f).get("robot", "")
    except (OSError, ValueError, AttributeError):
        return None
    p = os.path.normpath(p if os.path.isabs(p) else os.path.join(root, p))
    return p if os.path.isfile(p) else None


def remember_robot(root, path):
    import json
    p = os.path.abspath(path)
    try:                                       # relative, so a moved simulator folder keeps working
        rel = os.path.relpath(p, root)
        p = p if rel.startswith("..") else rel.replace("\\", "/")
    except ValueError:
        pass
    try:
        os.makedirs(os.path.join(root, "tuning"), exist_ok=True)
        with open(_settings_file(root), "w", encoding="utf-8") as f:
            json.dump({"robot": p}, f, indent=2)
    except OSError:
        pass


class SimApp:
    def __init__(self, root_dir, config_path, plugins=True):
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
        self.replay = ReplayRecorder()         # pictures of the run, for the Replay player
        self.rp = None                         # replay player state while replaying
        self.tuner = None                      # shot tuner state while its panel is open
        self.ov = {k: False for k, _ in OV_ITEMS}
        self.ov.update({"ghost": "off", "frame": "A1 corner"})
        self.side_tab = "main"                 # right column tab: main (score / test bench / shot tuner), overlays, constants
        self._extra = None                     # this frame's overlay data (computed at most once)
        cfg = load_config(config_path)
        self.robot = Robot(cfg, cfg.get("alliance", "red"))
        self.world.add_robot(self.robot)
        self.world.reset_field()
        self.match = Match(self.world)
        self.match.listeners.append(self.on_phase)

        self.field_view = FieldView(self.world)
        self.robot_views = [RobotView(self.robot)]
        self.overlay = Overlay()
        self.robot_cam = RobotCamera(self)     # renders the robot camera's picture; tags are found in it
        self.cam = OrbitCamera()
        self.gamepad1, self.gamepad2 = Gamepad(), Gamepad()
        self.keys_target = "GP1"            # which gamepad the keyboard stands in for: GP1, GP2 or Both
        self.runner = None
        self.mode = "sandbox"
        self.paused = False
        self.speed = 1.0
        self.sim_rate, self.sim_cpu = 1.0, 0.0
        self._last_sim_wall, self._step_count = 0.0, 0
        self._rate_real = self._rate_sim = self._rate_cpu = 0.0
        self.acc = 0.0
        self.show_sensors = False
        self.drag = None
        self.error_text = ""
        self.status_text, self.status_until = "", 0.0
        self.hud_timer = 0.0
        self.autos, self.teleops = [], []
        self.editor = Editor(self)
        self.bench = TestBench(self)
        self.controller = Controller(self)
        self.const_tab = ConstTab(self)
        import builtins
        self.key_reader = KeyReader(builtins.base, on_note=lambda t: self.status(t, seconds=12))
        self.key_binds = keymap.load_binds()      # keyboard key for each gamepad control (Keys tab)
        self.use_gamepads = keymap.load_gamepads_on()
        self._had_focus = True
        self.focus_trust = True                    # False once the window's focus reports are shown to be wrong
        self._focus_flips = []
        self._direct_seen = 0.0                   # last time System direct saw a key held
        self._direct_wait = []                    # times of key presses the window got (System direct check)
        self._direct_misses = 0
        self._spin_since = None
        self.direct_keys = None                   # "System direct" keyboard reader (Keys tab)
        self._direct_prev = set()
        self.reader_choice = keymap.READERS[0]
        self.keys_tab = KeysTab(self)
        self.build_ui()
        self.load_opmodes()
        self.set_reader(keymap.load_reader(), save=False)        # the keyboard reader chosen in the Keys tab
        self.controllers = keymap.Controllers(on_note=lambda t: (self.status(t, seconds=12), self.keys_tab.build()))
        changed = [n for c, n, _f, _v in keymap.CONTROLS if self.key_binds.get(c) != keymap.DEFAULT_BINDS.get(c)]
        if changed:
            self.status("Your own keys from the Keys tab are on (" + ", ".join(changed[:4])
                        + (" ..." if len(changed) > 4 else "") + "). Keys tab > Defaults puts W/A/S/D and the "
                        "arrows back.", seconds=15)
        if self.robot_views[0].model_error:
            self.status(self.robot_views[0].model_error, error=True)
        self.plugins = PluginManager(self, root_dir, load=plugins)      # add-ons in plugins/ (last: they use all the rest)

    # ================================================================== UI
    def build_ui(self):
        a = UI_ASPECT
        X0 = -a / 2 + 0.01
        self.top = Group()
        t = self.top
        y = 0.495
        x = X0
        # Menu bar (like a desktop program): every mode, window and setting is in one of these menus. Hold Ctrl
        # over any entry or button to see what it does. The right end of the bar shows the current settings.
        self.mode_btns = {}
        self.pause_btn, self.replay_btn, self.tuner_btn, self.help_btn = Stub(), Stub(), Stub(), Stub()
        self.speed_cycle = Choice([f"{s:g}x" for s in SPEEDS], "1x", self.set_speed)
        self.cam_cycle = Choice(["audience", "top", "red", "blue", "follow"], "audience", self.set_camera)
        self.alliance_cycle = Choice(["red", "blue"], self.robot.alliance, self.set_alliance)
        self.keys_cycle = Choice(["GP1", "GP2", "Both"], self.keys_target, self.set_keys_target)
        self.menubar = MenuBar(t, X0, y, [
            ("File", self._menu_file), ("Robot", self._menu_robot), ("Mode", self._menu_mode), ("Simulation", self._menu_sim),
            ("View", self._menu_view), ("Window", self._menu_window), ("Tools", lambda: self.plugins.menu_tools()),
            ("Plugins", lambda: self.plugins.menu_plugins()), ("Controls", self._menu_controls),
            ("Help", self._menu_help)], width=a - 0.02)
        self.menu_status = label(t, "", a / 2 - 0.015, y - 0.006, 0.62, color.rgb(0.7, 0.75, 0.82))
        self.menu_status.origin = (0.5, 0.5)
        self._build_overlay_menu()

        # ---------------- replay bar (bottom middle)
        self.replay_bar = Group()
        g = self.replay_bar
        bx, by = -0.43, -0.29
        panel(g, bx, by, 0.86, 0.09)
        bx += 0.012
        by -= 0.01
        button(g, "Start", bx, by, 0.055, on_click=lambda: self.replay_seek(0.0, absolute=True))
        button(g, "Back", bx + 0.06, by, 0.05, on_click=lambda: self.replay_step(-1))
        self.rp_play_btn = button(g, "Play", bx + 0.115, by, 0.065, on_click=self.replay_play, col=BTN_GO)
        button(g, "Next", bx + 0.185, by, 0.05, on_click=lambda: self.replay_step(+1))
        self.rp_speed = Cycle(g, bx + 0.24, by, 0.1, ["0.1x", "0.25x", "0.5x", "1x", "2x", "4x"], "1x",
                              lambda v: None, prefix="Speed ")
        self.rp_time = label(g, "", bx + 0.35, by - 0.006, 0.68, color.rgb(1, 0.9, 0.5))
        button(g, "Save", bx + 0.52, by, 0.065, on_click=self.save_replay, col=BTN_ON)
        button(g, "Open", bx + 0.59, by, 0.065, on_click=self.open_replay)
        button(g, "MP4", bx + 0.66, by, 0.065, on_click=self.export_mp4, col=BTN_ON)
        button(g, "Exit replay", bx + 0.73, by, 0.105, on_click=self.toggle_replay, col=BTN_STOP)
        self.rp_slider = g.add(Slider(0, 1, default=0, dynamic=True, parent=ui_root(), x=bx + 0.02,
                                      y=by - 0.055, scale=(1.62, 0.9)))
        self.rp_slider.knob.text_entity.enabled = False
        self.rp_slider.on_value_changed = self._replay_slider
        self.replay_bar.show(False)

        # ---------------- left panel: opmodes + telemetry
        self.left = Group()
        g = self.left
        panel(g, X0, 0.455, 0.42, 0.82)
        x, y = X0 + 0.015, 0.445
        label(g, "OPMODES", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        button(g, "Reload (F5)", x + 0.27, y + 0.004, 0.11, on_click=lambda: self.on_input("f5"),
               tooltip="Compile and load the OpModes again after you changed the code.")
        y -= 0.038
        button(g, "Upload files...", x, y, 0.19, 0.03, on_click=self.upload_code, col=BTN_ON, text_size=0.66,
               tooltip="Add .java or .py OpMode files to the simulator.")
        button(g, "Upload folder...", x + 0.2, y, 0.19, 0.03, on_click=self.upload_folder, col=BTN_ON, text_size=0.66,
               tooltip="Add your team's whole code folder (e.g. TeamCode). It is copied again each time you reload.")
        y -= 0.036
        label(g, "Pick an OpMode, press INIT, then START.", x, y, 0.62, color.rgb(0.65, 0.85, 1))
        y -= 0.028
        label(g, "Autonomous", x, y, 0.7, color.rgb(0.8, 0.8, 0.8))
        y -= 0.025
        self.auto_cycle = Cycle(g, x, y, 0.39, [], None, lambda v: None,
                                tooltip="Click to pick the next autonomous OpMode.")
        y -= 0.037
        self.auto_btns = [button(g, "INIT", x, y, 0.12, on_click=lambda: self.init_opmode("auto"), tooltip=INIT_TIP),
                          button(g, "START", x + 0.135, y, 0.12, on_click=self.start_opmode, col=BTN_GO,
                                 tooltip=START_TIP),
                          button(g, "STOP", x + 0.27, y, 0.12, on_click=self.stop_opmode, col=BTN_STOP,
                                 tooltip=STOP_TIP)]
        y -= 0.045
        label(g, "TeleOp", x, y, 0.7, color.rgb(0.8, 0.8, 0.8))
        y -= 0.025
        self.tele_cycle = Cycle(g, x, y, 0.39, [], None, lambda v: None,
                                tooltip="Click to pick the next TeleOp (driver-controlled) OpMode.")
        y -= 0.037
        self.tele_btns = [button(g, "INIT", x, y, 0.12, on_click=lambda: self.init_opmode("teleop"), tooltip=INIT_TIP),
                          button(g, "START", x + 0.135, y, 0.12, on_click=self.start_opmode, col=BTN_GO,
                                 tooltip=START_TIP),
                          button(g, "STOP", x + 0.27, y, 0.12, on_click=self.stop_opmode, col=BTN_STOP,
                                 tooltip=STOP_TIP)]
        y -= 0.045
        self.match_y = y
        self.match_btns = [button(g, "START MATCH", x, y, 0.19, 0.04, on_click=self.start_match, col=BTN_GO,
                                  text_size=0.85, tooltip="Start a full match: the autonomous above, then the TeleOp."),
                           button(g, "ABORT", x + 0.2, y, 0.09, 0.04, on_click=self.abort_match, col=BTN_STOP,
                                  tooltip="Stop the match now."),
                           button(g, "Human: auto", x + 0.295, y, 0.095, 0.04, on_click=self.toggle_hp,
                                  text_size=0.62,
                                  tooltip="Human player. auto: the simulator enters the NECTAR for you. "
                                          "N key: you press N to enter it.")]
        self.hp_btn = self.match_btns[2]
        y -= 0.047
        self.start_btn = button(g, "Start spot: random", x, y, 0.19, 0.036, on_click=self.toggle_random_start,
                                tooltip="Where START MATCH puts the robots: a random spot on their wall, "
                                        "or each robot's normal start. Click to switch.")
        button(g, "New start spot", x + 0.2, y, 0.19, 0.036, on_click=self.shuffle_start,
               tooltip="Move the robots to a new random start spot now, to try your autonomous from there.")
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
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        self.timer_text = label(g, "SANDBOX", x, y, 1.6, color.white)
        y -= 0.06
        self.score_red = label(g, "", x, y, 1.4, color.rgb(1, 0.35, 0.35))
        self.score_blue = label(g, "", x + 0.17, y, 1.4, color.rgb(0.45, 0.6, 1))
        y -= 0.055
        self.breakdown_red = label(g, "", x, y, 0.6, color.rgb(1, 0.75, 0.75))
        self.breakdown_blue = label(g, "", x + 0.17, y, 0.6, color.rgb(0.75, 0.82, 1))
        y -= 0.31
        label(g, "EVENTS", x, y, 0.85, color.rgb(1, 0.85, 0.3))
        y -= 0.03
        self.events_text = label(g, "", x, y, 0.6, color.rgb(0.85, 0.85, 0.85))

        # ---------------- right column: Window menu picks the panel; this button goes back to the score
        self.tabbar = Group()
        self.tab_btns = {}
        self.back_btn = button(self.tabbar, "< Score", XR, 0.455, 0.12, 0.034, on_click=lambda: self.select_tab("main"),
                               text_size=0.64, tooltip="Back to the score panel (Window menu has all panels).")

        self.help_text = Text(HELP, parent=ui_root(), position=(0, -0.448), origin=(0, 0), scale=0.62,
                              color=color.rgb(0.75, 0.75, 0.78))
        self.status_label = Text("", parent=ui_root(), position=(0, -0.395), origin=(0, 0), scale=0.85,
                                 color=color.rgb(1, 0.9, 0.4))
        # frame rate (bottom right), so a slow computer is easy to spot
        self.fps_label = Text("", parent=ui_root(), position=(a / 2 - 0.012, -0.482), origin=(0.5, -0.5), scale=0.62,
                              color=color.rgb(0.7, 0.72, 0.76))
        self._fps_n, self._fps_t = 0, time_mod.perf_counter()
        self.software_gl = self._check_renderer()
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
        if self.tuner:
            self.toggle_tuner()
        if self.rp:
            self.toggle_replay()
        if self.mode == "editor" and m != "editor":
            self.editor.close()
            self.robot.reset_hardware()
        if self.mode == "test" and m != "test":
            self.bench.close()
        if m not in ("sandbox", "test") or self.mode == "match":
            self.stop_opmode()
            if self.match.running:
                self.match.abort()
        self.mode = m
        for k, b in self.mode_btns.items():
            b.color = BTN_ON if k == m else BTN
        editor = m == "editor"
        self.panels_hidden = False
        self.left.show(not editor)
        self.help_text.enabled = not editor
        for b in self.auto_btns + self.tele_btns:
            b.enabled = m in ("sandbox", "test")
        for b in self.match_btns:
            b.enabled = m == "match"
        if editor:
            self.editor.open()
        elif m == "test":
            self.bench.open()
            self.status("Test bench: spin motors, press buttons, drop balls at the intake, check the camera picture")
        elif m == "match":
            self.status("Pick your AUTO and TELEOP, then press START MATCH. (Robot starts at its start pose.)")
        self.timer_text.text = {"sandbox": "SANDBOX", "match": "MATCH READY", "editor": "", "test": "TEST BENCH"}[m]
        self.show_side()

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
        if notes or any(e.startswith("Java compile") for e in errors):
            self._say_missing_libraries()
        if not errors:
            self.status(sync_note + f"Loaded {len(self.autos)} autonomous and {len(self.teleops)} teleop OpModes from /opmodes")

    # ---------------- libraries (java_libs/): Road Runner, Pedro Pathing and so on
    def _say_missing_libraries(self):
        """Put the libraries (and FTC SDK parts) the code needs but the simulator doesn't have in the left panel."""
        from sim.libraries import missing_libraries
        try:
            libs, sdk = missing_libraries(self.opmode_dir)
        except Exception:
            return                              # only a hint: never in the way of loading
        head = ""
        if libs:
            head += "Missing library: " + ", ".join(libs[:4]) + (" ..." if len(libs) > 4 else "") + \
                    "\nAdd it with File > Upload library...\n"
        if sdk:
            head += "Not in the simulator: " + ", ".join(sdk[:5]) + (" ..." if len(sdk) > 5 else "") + "\n"
        self.error_text = (("Note: " if self.error_text.startswith("Note:") else "") + head
                           + self.error_text.removeprefix("Note: "))[:900] if head else self.error_text

    def _add_libraries(self, paths):
        """Copy library files into java_libs/ and load the code again. Returns what happened, as text."""
        from sim import libraries
        self.stop_opmode()                      # a running OpMode keeps the library files open
        added, replaced, bad = libraries.add(paths)
        if added:
            self.load_opmodes()
        out = []
        if added:
            out.append("Added: " + ", ".join(added) + ".")
        if replaced:
            out.append("Replaced: " + ", ".join(replaced) + ".")
        out += [f"Not added: {n}: {why}." for n, why in bad]
        left = libraries.missing_libraries(self.opmode_dir)[0] if added else []
        if left:
            out.append("Your code still needs: " + ", ".join(left) + ".")
        return "\n\n".join(out) or "These libraries were already added."

    def upload_library(self):
        """Add .jar / .aar libraries. If the code misses some and they are on this PC, offers those first."""
        from . import dialogs
        from sim import libraries
        if self._offer_libraries(self.opmode_dir, ask_file=False):
            return
        cache = libraries.gradle_cache()
        paths = dialogs.open_files("Choose the library files (.jar or .aar)",
                                   [("Libraries", "*.jar *.aar"), ("All files", "*.*")],
                                   initialdir=cache if os.path.isdir(cache) else os.path.expanduser("~"))
        if paths:
            dialogs.show_info("Upload library", self._add_libraries(paths))

    def _offer_libraries(self, folder, ask_file=True):
        """The code in `folder` misses libraries: offer the ones Android Studio has on this PC, or to pick the files.
        Returns True if libraries were added."""
        from . import dialogs
        from sim import libraries
        try:
            libs = libraries.missing_libraries(folder)[0]
            if not libs:
                return False
            subs = [folder] + ([os.path.join(folder, n) for n in self.code_folders()] if folder == self.opmode_dir else [])
            found = []
            for sub in subs:
                found += [p for p in libraries.find_on_pc(sub, linked_source(sub)) if p not in found]
        except OSError:
            return False
        names = ", ".join(libs[:6]) + (" ..." if len(libs) > 6 else "")
        if found:
            files = "\n".join("- " + os.path.basename(p) for p in found[:12]) + ("\n..." if len(found) > 12 else "")
            if dialogs.ask_yes_no("Add your libraries?", f"Your code needs: {names}\n\nThese files on this PC have it. "
                                                         f"Add them to the simulator?\n\n{files}"):
                dialogs.show_info("Libraries", self._add_libraries(found))
                return True
        elif ask_file and dialogs.ask_yes_no(
                "Your code needs a library", f"Your code needs: {names}\n\nWithout it, the files that use it are skipped. It "
                "isn't on this PC (or your build.gradle doesn't name it). Do you have its .jar or .aar file, to add it now?\n"
                "(Later: File > Upload library...)"):
            paths = dialogs.open_files("Choose the library files (.jar or .aar)", [("Libraries", "*.jar *.aar")],
                                       initialdir=os.path.expanduser("~"))
            if paths:
                dialogs.show_info("Libraries", self._add_libraries(paths))
                return True
        return False

    def remove_libraries(self):
        from . import dialogs
        from sim import libraries
        names = [os.path.basename(p) for p in libraries.installed()]
        if not names:
            self.status("No libraries added yet. Add one with File > Upload library...")
            return
        k = dialogs.pick_many("Remove libraries", "Tick the libraries to remove from the simulator:", names,
                              [False] * len(names), ok="Remove")
        if not k:
            return
        self.stop_opmode()
        try:
            libraries.remove([names[i] for i in k])
            problem = None
        except OSError as ex:
            problem = ex
        self.load_opmodes()
        if problem:
            self.status(f"Could not remove it: {problem}", error=True)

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
        self.load_opmodes()
        self._offer_libraries(dest)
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
        from sim.robot import missing_devices
        miss = missing_devices(self.robot.cfg, dest)
        if found and miss and dialogs.ask_yes_no(
                "Make a robot for this code?",
                f"This code uses {len(miss)} device name{'s' if len(miss) != 1 else ''} that the robot "
                f"\"{self.robot.cfg.get('name', '')}\" doesn't have:\n\n" + ", ".join(n for n, _, _ in miss[:10])
                + (" ..." if len(miss) > 10 else "") + "\n\nIts OpModes would stop with an error. Make a new robot from the "
                "code, with these names?\n(You can also do it later: Robot > Make a robot from my code.)"):
            self.robot_from_my_code(dest)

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
        if "find a hardware device with name" in tb or "No device named" in tb:
            self.status("The robot doesn't have a device your code asks for. Robot > Make a robot from my code builds one "
                        "that does.", error=True, seconds=20)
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
        self.start_btn.text = "Start spot: random" if self.match.random_start else "Start spot: fixed"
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
        self.hp_btn.text = "Human: auto" if self.match.auto_human_player else "Human: N key"

    # ================================================================== top bar actions
    def reset_field(self):
        self.stop_opmode()
        if self.match.running:
            self.match.abort()
        self.world.reset_field()
        self.match.sandbox_pending = {"red": 0, "blue": 0}
        self.field_view.sync_balls(force=True)
        self.new_report()
        self.plugins.emit("reset")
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

    # ================================================================== overlays
    def _build_overlay_menu(self, x=None, y=None):
        """Overlays tab (right column): one switch per overlay."""
        g = self.ov_group = Group()
        XR = UI_ASPECT / 2 - 0.36
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        label(g, "OVERLAYS", x, y, 0.95, color.rgb(1, 0.85, 0.3))
        button(g, "All on", x + 0.17, y + 0.004, 0.072, 0.026, on_click=lambda: self.set_all_overlays(True),
               text_size=0.6)
        button(g, "All off", x + 0.248, y + 0.004, 0.072, 0.026, on_click=lambda: self.set_all_overlays(False),
               text_size=0.6)
        y -= 0.04
        self.ov_btns = {}
        for key, txt in OV_ITEMS:
            col = OV_SWATCH.get(key)
            if col is not None:
                g.add(Entity(parent=ui_root(), model="quad", origin=(-0.5, 0.5), position=(x, y - 0.009, 0),
                             scale=(0.012, 0.012), color=COLS[col]))
            self.ov_btns[key] = button(g, txt, x + 0.018, y, 0.302, 0.028,
                                       on_click=lambda k=key: self.set_overlay(k, not self.ov[k]), text_size=0.62)
            y -= 0.032
        y -= 0.006
        self.ov_cycles = {}
        for key, prefix, opts in (("ghost", "Ghost (code's position): ", ["off", "telemetry", "odometry"]),
                                  ("frame", "Telemetry X/Y from: ", list(overlay_data.FRAMES))):
            self.ov_cycles[key] = Cycle(g, x, y, 0.32, opts, self.ov[key],
                                        lambda v, key=key: self.set_overlay(key, v), h=0.028, prefix=prefix)
            y -= 0.032
        button(g, "Clear trail", x, y, 0.12, 0.028, on_click=self.clear_trail, text_size=0.62)
        y -= 0.038
        self.ov_info = label(g, "", x, y, 0.55, color.rgb(0.8, 0.9, 1))
        self._ov_refresh()
        g.show(False)

    def _ov_refresh(self):
        for k, b in getattr(self, "ov_btns", {}).items():
            on = self.ov[k]
            b.color = BTN_ON if on else BTN
            b.text = ("on    " if on else "off   ") + dict(OV_ITEMS)[k]

    def toggle_overlay_menu(self):
        self.select_tab("main" if self.side_tab == "overlays" else "overlays")

    def select_tab(self, t):
        if t == "constants" and self.mode == "editor":
            return
        self.side_tab = t
        self.show_side()
        if t == "overlays":
            self._ov_info()

    def show_side(self):
        """Right column: the tab bar, then the chosen tab (score / test bench / shot tuner, overlays, constants)."""
        hidden = getattr(self, "panels_hidden", False) or self.mode == "editor"
        main = self.side_tab == "main"
        self.tabbar.show(not hidden and not main)
        first = "Shot tuner" if self.tuner else ("Test bench" if self.mode == "test" else "Score")
        self.back_btn.text = "< " + first
        self.right.show(not hidden and main and not self.tuner and self.mode != "test")
        if self.mode == "test":
            self.bench.group.show(not hidden and main)
        if self.tuner:
            self.tuner["group"].show(not hidden and main)
        self.ov_group.show(not hidden and self.side_tab == "overlays")
        want = not hidden and self.side_tab == "constants"
        if want != self.const_tab.visible:
            self.const_tab.show(want)
        want = not hidden and self.side_tab == "keys"
        if want != self.keys_tab.visible:
            self.keys_tab.show(want)
        self._ov_refresh()

    SENSOR_KEYS = ("distance", "camera", "tags", "touch")
    PHYSICS_KEYS = ("wheels", "velocity", "imu", "power", "shot")

    def _overlays_on(self):
        return any(self.ov[k] for k, _ in OV_ITEMS) or self.ov["ghost"] != "off"

    def set_all_overlays(self, on):
        for k, _ in OV_ITEMS:
            self.ov[k] = on
        self.set_overlay("ghost", "telemetry" if on else "off")
        if "ghost" in self.ov_cycles:
            self.ov_cycles["ghost"].set_options(self.ov_cycles["ghost"].options, self.ov["ghost"])

    def set_overlay(self, key, v):
        self.ov[key] = v
        sensors = any(self.ov[k] for k in self.SENSOR_KEYS)
        if sensors != self.show_sensors:
            self.show_sensors = sensors
            for rv in self.robot_views:
                rv.set_markers_visible(self.show_sensors or self.mode == "editor")
        self._ov_refresh()
        self._ov_info()
        if self.rp:
            self._rp_show()

    def clear_trail(self):
        self.overlay.clear_trail()
        self.overlay.hide_trail()

    def overlay_extra(self):
        """Overlay data for this frame (recorded into the replay too); computed at most once a frame."""
        if self._extra is None:
            r = self.robot
            # sensor beams / camera views: every frame while shown, else 10x a second (only for the replay)
            last = getattr(self, "_sensor_cache", None)
            live = any(self.ov[k] for k in self.SENSOR_KEYS + self.PHYSICS_KEYS)
            if live or last is None or abs(self.world.time - last[0]) >= 0.1:
                sl, sb = overlay_data.sensor_data(self.world, r)
                pl, pb = overlay_data.physics_data(self.world, r)
                last = self._sensor_cache = (self.world.time, (sl + pl, sb + pb))
            lines, labels = last[1]
            ex = {"rid": r.id, "lines": lines, "labels": labels, "gt": None, "go": None}
            if self.runner:
                p = overlay_data.parse_pose(self.runner.telemetry.lines)
                if p:
                    ex["gt"] = [round(p["x"], 2), round(p["y"], 2),
                                None if p["h"] is None else round(p["h"], 4), p["from"]]
                    self._gt_last = (ex["gt"], self.world.time)
                elif getattr(self, "_gt_last", None):          # keep the last position it reported
                    ex["gt"] = self._gt_last[0]
                    ex["gt_age"] = round(self.world.time - self._gt_last[1], 1)
            if any(c["type"] == "odometry" for c in r.components):
                ex["go"] = [round(v, 3) for v in r.odo]
            self._extra = ex
        return self._extra

    def _ghost_pose(self, ex):
        """(pose dict in the code's frame, frame name, source text) for the chosen ghost source."""
        src = self.ov["ghost"]
        if not ex or src == "off":
            return None, None, ""
        if src == "telemetry" and ex.get("gt"):
            x, y, h, frm = ex["gt"]
            age = ex.get("gt_age")
            src = f"telemetry '{frm}'" + (f", last said {age:.1f} s ago" if age else "")
            return {"x": x, "y": y, "h": h}, self.ov["frame"], src
        if src == "odometry" and ex.get("go"):
            x, y, h = ex["go"]
            return {"x": x, "y": y, "h": h}, "field center", "odometry"
        return None, None, ""

    def _ghost_xy(self, ex):
        pose, frame, _ = self._ghost_pose(ex)
        return overlay_data.to_field(pose["x"], pose["y"], frame) if pose else None

    def _ov_info(self):
        if not self.ov_group.items or not self.ov_group.items[0].enabled:
            return
        src = self.ov["ghost"]
        ex = self._extra or (self.overlay_extra() if not self.rp else None)
        if src == "telemetry":
            if ex and ex.get("gt"):
                t = f"Reading '{ex['gt'][3]}' from telemetry"
            else:
                t = ("No position in the telemetry yet. The ghost reads\n"
                     "lines like \"Robot X / Y ft: 1.6 / 2.7\"\nor \"Robot X ft\" + \"Robot Y ft\"")
        elif src == "odometry":
            t = "Odometry (Pinpoint) pose, field center frame" if ex and ex.get("go") is not None \
                else "This robot has no odometry device"
        else:
            t = "Ghost: off"
        self.ov_info.text = t + ("\nTrail: the real path" + (" + the code's path" if src != "off" else "")
                                 if self.ov["trail"] else "")

    def draw_overlays_live(self):
        ov = self.overlay
        if self.mode == "editor" or not self._overlays_on():
            ov.hide_sensors()
            ov.show_grid(False)
            ov.ghost.enabled = False
            ov.hide_trail()
            return
        ex = self.overlay_extra()
        self._draw_lines(ex)
        pose, frame, src = self._ghost_pose(ex)
        r = self.robot
        ov.draw_ghost(r, pose, frame, src, (r.x, r.y, r.th))
        if self.ov["trail"]:
            ov.draw_trail(ov.real_pts, ov.ghost_pts if self.ov["ghost"] != "off" else [], self._trail_col(r))
        else:
            ov.hide_trail()

    def _draw_lines(self, ex):
        """Sensor / physics lines and labels of the overlays that are switched on (plus the field tiles)."""
        cat = overlay_data.CATEGORY
        on = {k for k, _ in OV_ITEMS if self.ov[k]}
        lines = [ln for ln in ex.get("lines") or [] if cat.get(ln[6]) in on]
        labels = [lb for lb in ex.get("labels") or [] if cat.get(lb[4]) in on]
        if "grid" in on or getattr(self.overlay, "grid", None) is not None:
            self.overlay.show_grid("grid" in on, *overlay_data.grid_data())
        if lines or labels:
            self.overlay.draw_sensors(lines, labels)
        else:
            self.overlay.hide_sensors()

    @staticmethod
    def _trail_col(r):
        return color.rgba(1, 0.45, 0.45, 0.9) if r.alliance == "red" else color.rgba(0.45, 0.6, 1, 0.9)

    def draw_overlays_replay(self, rec, idx):
        """Replay: draw the recorded overlay data of frame idx (and the trail up to it)."""
        ov = self.overlay
        f = rec.frames[idx]
        ex = f.extra
        if not ex or not self._overlays_on():
            ov.hide_sensors()
            ov.show_grid(False)
            ov.ghost.enabled = False
            ov.hide_trail()
            return
        views = self.rp.get("views") or self.robot_views
        rv = next((v for v in views if v.robot.id == ex["rid"]), None)
        robot = rv.robot if rv else self.robot
        true = next(((x, y, th) for i, x, y, th in f.robots if i == ex["rid"]), (0.0, 0.0, 0.0))
        self._draw_lines(ex)
        pose, frame, src = self._ghost_pose(ex)
        ov.draw_ghost(robot, pose, frame, src, true)
        if self.ov["trail"]:
            step = max(1, idx // 1500)
            real, ghost = [], []
            for k in range(0, idx + 1, step):
                fk = rec.frames[k]
                p = next(((x, y) for i, x, y, th in fk.robots if i == ex["rid"]), None)
                if p:
                    real.append(p)
                ghost.append(self._ghost_xy(fk.extra) if self.ov["ghost"] != "off" else None)
            ov.draw_trail(real, ghost, self._trail_col(robot))
        else:
            ov.hide_trail()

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
        self.stop_opmode()                     # its code holds the old robot's motors
        cfg = load_config(path)
        self.config_path = path
        remember_robot(self.root_dir, path)
        self.robot.alliance = cfg.get("alliance", "red")
        self.robot.apply_config(cfg)
        self.robot.reset_pose()
        self.world.preload_robots()
        self.robot_views[0].rebuild()
        self.robot_views[0].set_markers_visible(self.mode == "editor" or self.show_sensors)
        self.alliance_cycle.set_options(["red", "blue"], self.robot.alliance)
        self.plugins.emit("robot", cfg)
        self.status(f"Loaded robot config {os.path.basename(path)}")

    # ================================================================== input
    def typing(self):
        return False

    def over_ui(self):
        e = mouse.hovered_entity
        return e is not None and e.has_ancestor(camera.ui)

    # ---------------- menu bar contents (built each time a menu opens, so the check marks are current)
    @staticmethod
    def _item(text, action, check=None, key="", tip="", enabled=True):
        return dict(text=text, action=action, check=check, key=key, tip=tip, enabled=enabled)

    def _menu_file(self):
        I = self._item
        return [
            I("Upload code files...", self.upload_code, tip="Add .java or .py OpMode files to the simulator."),
            I("Upload code folder...", self.upload_folder,
              tip="Add your team's whole code folder (e.g. TeamCode). It is copied again each time you reload."),
            I("Upload library...", self.upload_library,
              tip="Add a library your code uses (Road Runner, Pedro Pathing...): a .jar or .aar file."),
            I("Remove libraries...", self.remove_libraries, tip="See the libraries you added and remove some."),
            I("Reload OpModes", self.load_opmodes, key="F5",
              tip="Compile and load the OpModes again after you changed the code."),
            None,
            I("Save report", self.save_report,
              tip="Save a summary of this run (shots, points, bumps, errors) to the reports folder."),
            I("Open replay file...", self.open_replay, tip="Watch a run you saved before."),
        ]

    # ---------------- robots: one file per robot in robots/, any team can have its own
    def robot_files(self):
        """[(name shown, path)] of the robots in robots/."""
        import json
        folder, out = os.path.join(self.root_dir, "robots"), []
        for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
            if f.endswith(".json"):
                p = os.path.join(folder, f)
                try:
                    with open(p, encoding="utf-8") as fh:
                        out.append((str(json.load(fh).get("name") or f[:-5]), p))
                except (OSError, ValueError, AttributeError):
                    continue
        return out

    def _menu_robot(self):
        I = self._item
        same = os.path.normcase(os.path.abspath(self.config_path))
        out = [I(n if len(n) < 34 else n[:32] + "...", lambda p=p: self.load_robot_config(p),
                 check=os.path.normcase(os.path.abspath(p)) == same,
                 tip="Use this robot. It opens again next time.") for n, p in self.robot_files()[:12]]
        return out + [None,
                      I("Make a robot from my code...", self.robot_from_my_code,
                        tip="Reads the device names in your code and builds a robot that has them, with your wheels, "
                            "intake and shooter."),
                      I("Edit this robot...", lambda: self.set_mode("editor"),
                        tip="Size, weight, motors, sensors, camera and 3D model."),
                      I("Open robot file...", self.open_robot_file, tip="Use a robot (.json) someone sent you.")]

    def open_robot_file(self):
        from . import dialogs
        p = dialogs.open_file("Open robot", [("Robot", "*.json")], initialdir=os.path.join(self.root_dir, "robots"))
        if p:
            self.load_robot_config(p)

    def code_folders(self):
        return [d for d in sorted(os.listdir(self.opmode_dir))
                if os.path.isdir(os.path.join(self.opmode_dir, d)) and not d.startswith((".", "__")) and d != "java"] \
            if os.path.isdir(self.opmode_dir) else []

    def robot_from_my_code(self, folder=None):
        """Build a robot config from uploaded code (sim/robot_maker.py), save it in robots/ and use it."""
        from . import dialogs
        from sim.robot import save_config
        from sim.robot_maker import robot_from_code
        if folder is None:
            names = self.code_folders()
            if not names:
                self.status("Upload your code first (File > Upload code folder...), then make the robot from it.", error=True)
                return
            k = 0 if len(names) == 1 else dialogs.pick_one("Make a robot", "Which code is the robot for?", names)
            if k is None:
                return
            folder = os.path.join(self.opmode_dir, names[k])
        name = dialogs.ask_string("Name of the robot (for example your team)", os.path.basename(folder))
        if not name or not name.strip():
            return
        name = name.strip()
        fname = re.sub(r"[^\w\-]+", "_", name).strip("_") or "my_robot"
        path = os.path.join(self.root_dir, "robots", fname + ".json")
        if os.path.exists(path) and not dialogs.ask_yes_no("Replace robot?", f"There is already a robot robots/{fname}.json. "
                                                                          "Replace it? Your changes to it are lost."):
            return
        picked = [getattr(c, "_opmode_file", "") for cyc, lst in ((self.tele_cycle, self.teleops), (self.auto_cycle, self.autos))
                  for c in lst if c._opmode_name == cyc.value]
        cfg, notes = robot_from_code(folder, name, [f for f in picked if f])
        cfg["alliance"] = self.robot.alliance
        save_config(cfg, path)
        if self.mode == "editor":
            self.set_mode("sandbox")
        self.load_robot_config(path)
        dialogs.show_info("Your robot is ready", f"Made robots/{fname}.json from your code:\n\n"
                          + "\n".join("- " + n for n in notes)
                          + "\n\nThe code can't say how big your robot is or where the sensors, intake and shooter sit. "
                            "Set that in Robot > Edit this robot. Then press INIT and START.")

    def _menu_mode(self):
        I = self._item
        tips = {"sandbox": "Free practice: run any OpMode, move robots and balls with the mouse.",
                "match": "A full timed match: autonomous, then TeleOp, with scoring and a referee.",
                "editor": "Change the robot: size, motors, sensors, camera, 3D model.",
                "test": "Robot on a box, wheels in the air: check each motor and sensor."}
        names = {"sandbox": "Sandbox", "match": "Match", "editor": "Robot Editor", "test": "Test bench"}
        return [I(names[m], lambda m=m: self.set_mode(m), check=self.mode == m, tip=tips[m]) for m in names]

    def _menu_sim(self):
        I = self._item
        out = [I("Paused", self.toggle_pause, check=self.paused, key="P",
                 tip="Freeze the simulation. Again to continue."), None]
        for v in self.speed_cycle.options:
            out.append(I(f"Speed {v}", lambda v=v: self.speed_cycle.pick(v), check=self.speed_cycle.value == v,
                         tip="How fast the simulation runs compared to real time."))
        out += [None,
                I("Reset field", self.reset_field, tip="Put all balls and field pieces back where a match starts."),
                I("Reset robot", self.reset_robot, tip="Put your robot back on its start spot."),
                I("Add a dummy robot", self.add_dummy,
                  tip="Add a robot that just stands there: practice driving around or pushing other robots."),
                None]
        for v in ("red", "blue"):
            out.append(I(f"My robot is {v}", lambda v=v: self.alliance_cycle.pick(v),
                         check=self.robot.alliance == v, tip="Which alliance your robot plays for."))
        return out

    def _menu_view(self):
        I = self._item
        names = {"audience": "Audience", "top": "Top down", "red": "Red driver", "blue": "Blue driver",
                 "follow": "Follow the robot"}
        out = [I(f"Camera: {names[v]}", lambda v=v: self.cam_cycle.pick(v), check=self.cam_cycle.value == v,
                 key=str(k + 1), tip="Where you look from. Right-drag turns the view, wheel zooms, middle-drag moves it.")
               for k, v in enumerate(self.cam_cycle.options)]
        out += [None, I("Hide the panels", self.toggle_panels, check=getattr(self, "panels_hidden", False), key="Tab",
                        tip="Hide the side panels to see the whole field (also for a clean video).")]
        return out

    def _menu_window(self):
        I = self._item
        first = "Shot tuner" if self.tuner else ("Test bench" if self.mode == "test" else "Score")
        return [
            I(first, lambda: self.select_tab("main"), check=self.side_tab == "main",
              tip="Right side: match clock, points of both alliances, and what just happened."),
            I("Overlays", lambda: self.select_tab("overlays"), check=self.side_tab == "overlays",
              tip="Draw extra things on the field: sensor beams, camera view, paths, wheel forces, predicted shots."),
            I("Constants", lambda: self.select_tab("constants"), check=self.side_tab == "constants",
              enabled=self.mode != "editor",
              tip="Try other values for the numbers in your Java code without editing it (your files stay the same)."),
            I("Key settings", lambda: self.select_tab("keys"), check=self.side_tab == "keys",
              tip="Choose which keyboard key does which gamepad button."),
            None,
            I("Replay", self.toggle_replay, check=self.rp is not None,
              tip="Watch the last run again, frame by frame, or save it as a video (MP4)."),
            I("Shot tuner", self.toggle_tuner, check=self.tuner is not None,
              tip="Find the flywheel speed and angle that score from where the robot is."),
        ] + self.plugins.menu_windows()

    def _menu_controls(self):
        I = self._item
        who = {"GP1": "gamepad 1 (driver)", "GP2": "gamepad 2 (operator)", "Both": "both gamepads"}
        out = [I(f"Keyboard is {who[v]}", lambda v=v: self.keys_cycle.pick(v), check=self.keys_target == v,
                 key="F2" if v == "GP1" else "",
                 tip="Which gamepad the keyboard acts as. F2 switches. USB controllers are gamepad 1 and 2.")
               for v in self.keys_cycle.options]
        out += [None,
                I("Key settings...", lambda: self.select_tab("keys"),
                  tip="Choose which keyboard key does which gamepad button."),
                I("Key test", self._toggle_key_test, check=getattr(self, "key_test", False), key="F4",
                  tip="Shows each key the simulator receives, at the bottom. For keys that act strange.")]
        return out

    def _menu_help(self):
        I = self._item
        return [I("Help: all keys and mouse controls", self.toggle_help, check=getattr(self, "help_open", False),
                  key="F1", tip="How to run your code, and every key and mouse control."),
                None,
                I("Hold Ctrl over anything to see what it does", lambda: None, enabled=False)]

    def _toggle_key_test(self):
        self.key_test = not getattr(self, "key_test", False)
        self.status("Key test on: press keys, the bottom line shows what arrives (F4 again to stop)"
                    if self.key_test else "Key test off")

    def _menu_status_text(self):
        names = {"sandbox": "Sandbox", "match": "Match", "editor": "Robot Editor", "test": "Test bench"}
        bits = [names.get(self.mode, self.mode)]
        if self.paused:
            bits.append("PAUSED")
        if self.plugins.tool:
            bits.append(f"Tool: {self.plugins.tool['name'][:18]} (Esc)")
        bits += [f"Speed {self.speed_cycle.value}", f"Camera: {self.cam_cycle.value}",
                 f"Robot: {self.robot.alliance}", f"Keyboard: {self.keys_target}"]
        return "   |   ".join(bits)

    def _build_help(self):
        """Help panel (F1): the keys and mouse controls, grouped by topic."""
        g = self.help_group = Group()
        w, h = 1.12, 0.74
        x0, y0 = -w / 2, 0.39
        panel(g, x0, y0, w, h).color = color.rgba(0.05, 0.06, 0.08, 0.98)   # solid: the side panels stay hidden
        x, y = x0 + 0.025, y0 - 0.02
        label(g, "HELP", x, y, 1.1, color.rgb(1, 0.85, 0.3))
        button(g, "Close (F1)", x0 + w - 0.125, y0 - 0.015, 0.105, on_click=self.toggle_help, col=BTN_STOP)
        y -= 0.06
        for title, lines in HELP_SECTIONS:
            label(g, title, x, y, 0.78, color.rgb(0.65, 0.85, 1))
            y -= 0.03
            for ln in lines:
                label(g, ln, x + 0.015, y, 0.68, color.rgb(0.9, 0.92, 0.95))
                y -= 0.026
            y -= 0.018
        label(g, "Hold Ctrl with the mouse over any button or menu entry to see what it does. "
                 "Everything else is in the menus at the top.", x, y, 0.68, color.rgb(1, 0.9, 0.5))
        for e in g.items:
            e.z -= 10                         # in front of the side panels
        g.show(False)

    def toggle_help(self):
        if getattr(self, "help_group", None) is None:
            self._build_help()
        self.help_open = not getattr(self, "help_open", False)
        self.help_group.show(self.help_open)
        self.help_btn.color = BTN_STOP if self.help_open else BTN_ON

    def toggle_panels(self):
        """Tab: hide / show the side panels (also for a clean replay or MP4)."""
        self.panels_hidden = not getattr(self, "panels_hidden", False)
        self.left.show(not self.panels_hidden)
        self.show_side()
        for b in self.auto_btns + self.tele_btns:
            b.enabled = self.mode in ("sandbox", "test") and not self.panels_hidden
        for b in self.match_btns:
            b.enabled = self.mode == "match" and not self.panels_hidden

    def on_input(self, key):
        if self.typing():
            return
        if len(key) == 1 or key.endswith("arrow"):              # a key press reached the window
            if self._window_focused() is False:
                self._distrust_focus("a key arrived while it said the window was in the back")
            if self.direct_keys is not None:
                self._direct_wait.append(time_mod.perf_counter())
        if self.keys_tab.capturing and (self.direct_keys is None or key == "escape") and self.keys_tab.on_key(key):
            return
        if self.keys_tab.capturing and self.direct_keys is not None:
            return                                   # System direct: the key comes from the OS reader
        if self.rp and self.rp.get("export"):
            if key == "escape":
                self._export_end(ok=False)
            return
        if self.rp:
            if key == "space":
                self.replay_play()
            elif key in ("left arrow", "left arrow hold", ","):
                self.replay_step(-1)
            elif key in ("right arrow", "right arrow hold", "."):
                self.replay_step(+1)
            elif key == "home":
                self.replay_seek(0.0, absolute=True)
            elif key == "escape":
                self.toggle_replay()
            elif key == "tab":
                self.toggle_panels()
            elif key in ("scroll up", "scroll down") and not self.over_ui():
                self.cam.zoom(1 if key == "scroll up" else -1)
            elif key in ("1", "2", "3", "4", "5"):
                v = ["audience", "top", "red", "blue", "follow"][int(key) - 1]
                self.cam_cycle.set_options(self.cam_cycle.options, v)
                self.set_camera(v)
            return
        if self.menubar.is_open:
            if key == "escape":
                self.menubar.close()
                return
            if key == "left mouse down" and not self.menubar.owns(mouse.hovered_entity):
                self.menubar.close()
                return                       # a click next to an open menu only closes it
        if not self.menubar.is_open and self.plugins.input(key):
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
            self.toggle_panels()
        elif key == "f1":
            self.toggle_help()
        elif key == "f5":
            self.load_opmodes()
            self.plugins.reload(only_changed=True)
        elif key == "f2":
            self.keys_cycle.next()
        elif key == "f3":
            i = keymap.READERS.index(self.reader_choice) if self.reader_choice in keymap.READERS else 0
            self.set_reader(keymap.READERS[(i + 1) % len(keymap.READERS)])
            self.keys_tab.build()
        elif key == "f4":
            self._toggle_key_test()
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
            r.odo_origin = r.pinpoint_frame()
            if r.dummy:
                r.cfg["start_pose"] = {"x": r.x, "y": r.y, "heading": math.degrees(r.th)}
        self.drag = None

    # ---------------- gamepad
    def read_gamepad(self):
        """gamepad1 = USB controller 1, gamepad2 = USB controller 2. The keyboard stands in for gamepad 1,
        gamepad 2 or both (the "Keys:" button / F2), so one person can test a two-driver TeleOp."""
        hk = held_keys
        kb = self.mode != "editor" and not self.typing()
        kb = kb and not self.keys_tab.capturing
        binds = self.key_binds
        keys_axes = {f: 0.0 for f in ("left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y",
                                       "left_trigger", "right_trigger")}
        keys_btn = {"left_stick_button": 0, "right_stick_button": 0}
        for ctl, _name, field, val in keymap.CONTROLS:       # keys chosen in the Keys tab
            down = bool(kb and binds.get(ctl) and hk[binds[ctl]])
            if field in keys_axes:
                keys_axes[field] += val if down else 0.0
            else:
                keys_btn[field] = keys_btn.get(field, 0) or (1 if down else 0)
        target = self.keys_target
        ctl = getattr(self, "controllers", None)
        if ctl is not None:
            ctl.check_start_combo()
        for gp, num, use_keys in ((self.gamepad1, 1, target in ("GP1", "Both")),
                                  (self.gamepad2, 2, target in ("GP2", "Both"))):
            idx = ctl.index_for(num) if ctl is not None else (num - 1)
            prefix = keymap.Controllers.prefix(idx) if idx is not None else None
            if self.use_gamepads and prefix and ctl is not None:
                p = (lambda name, i=idx: ctl.axis(i, name) if (" stick " in f" {name} " and name.endswith((" x", " y")))
                     or name.endswith("trigger") else hk[f"{keymap.Controllers.prefix(i)} {name}"])
            elif self.use_gamepads and prefix:
                p = (lambda name, prefix=prefix: hk[f"{prefix} {name}"])
            else:
                p = (lambda name: 0)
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
            if gp is self.gamepad1:
                self._pad_axes = dict(axes)           # the gamepad's own sticks, before the keyboard (drift check)
            if use_keys:
                for a_, v in keys_axes.items():
                    if v:
                        axes[a_] = v if not a_.endswith("trigger") else max(v, axes[a_])
                for b_, v in keys_btn.items():
                    btn[b_] = btn[b_] or v
            for a_ in axes:                    # dead-zone: worn sticks don't rest exactly at 0 (stick drift)
                if abs(axes[a_]) < (0.05 if a_.endswith("trigger") else 0.15):
                    axes[a_] = 0.0
            for f_, v in self.bench.virtual(1 if gp is self.gamepad1 else 2).items():   # Test bench clicks
                if f_ in axes:
                    axes[f_] = v
                else:
                    btn[f_] = True
            gp._set(axes, btn)

    def set_keys_target(self, v):
        self.keys_target = v
        from ursina import input_handler
        n = len(getattr(input_handler, "gamepads", []) or [])
        who = {"GP1": "gamepad 1", "GP2": "gamepad 2", "Both": "gamepad 1 AND gamepad 2"}[v]
        self.status(f"Keyboard now controls {who}. USB controllers connected: {n} "
                    f"(the 1st is gamepad 1, the 2nd is gamepad 2). F2 switches.")

    # ================================================================== frame
    def _focus_guard(self):
        """Window lost the keyboard (clicked away, Alt-Tab): let go of every key. On Wayland desktops the key
        release can get lost on the way, and the robot would keep driving on a key that is no longer held."""
        if not self.focus_trust:
            return
        fg = self._window_focused()
        if fg is None:
            return
        if fg != self._had_focus:
            self._had_focus = fg
            now = time_mod.perf_counter()
            self._focus_flips = [t for t in self._focus_flips if now - t < 3.0] + [now]
            if len(self._focus_flips) > 6:          # flickering: this desktop doesn't report focus properly
                self._distrust_focus("the window's focus flickers")
                return
            if not fg:
                from ursina import held_keys
                for k in list(held_keys.keys()):
                    if not k.startswith("gamepad") and held_keys[k]:
                        held_keys[k] = 0
                self.key_reader._held.clear()

    def _distrust_focus(self, why):
        if self.focus_trust:
            self.focus_trust = False
            print(f"[keys] not using the window focus any more: {why}")

    @staticmethod
    def _window_focused():
        import builtins
        try:
            return builtins.base.win.getProperties().getForeground()
        except Exception:
            return None

    def set_reader(self, choice, save=True):
        """Keyboard reader: Panda3D by position (raw keys), Panda3D by letter, or System direct (from the OS)."""
        if self.direct_keys is not None:
            self.direct_keys.stop()
            self.direct_keys = None
            from ursina import held_keys
            for n in keymap.DIRECT_NAMES:
                held_keys[n] = 0
        msg = None
        if choice == "System direct":
            d = keymap.DirectKeys()
            msg = d.start()
            if msg:
                choice = keymap.READERS[0]
            else:
                self.direct_keys = d
        if choice != "System direct":
            if save:
                self.key_reader.auto = False
            self.key_reader.set_mode("letter" if choice == "Panda3D by letter" else "position")
        self.reader_choice = choice
        if save:
            keymap.save_reader(choice)
        if msg:
            self.status("System direct keyboard: " + msg, error=True, seconds=20)
        elif save:
            self.status(f"Keyboard reader: {choice}"
                        + (f" ({self.direct_keys.name})" if self.direct_keys else ""), seconds=8)

    def _direct_tick(self):
        """System direct: the keys held right now, from the OS (only while this window is in front)."""
        d = self.direct_keys
        if d is None:
            return
        from ursina import held_keys
        held = d.poll()
        if self.focus_trust and self._window_focused() is False:
            held = set()
        now = time_mod.perf_counter()
        if held:
            self._direct_seen = now
            self._direct_misses = 0
        for t in [t for t in self._direct_wait if now - t > 0.3]:      # the window got a key press 0.3 s ago:
            self._direct_wait.remove(t)                                # did the direct reader see a key then?
            if self._direct_seen < t - 0.05:
                self._direct_misses += 1
        if self._direct_misses >= 3:
            self._direct_misses = 0
            name = d.name
            self.set_reader(keymap.READERS[0], save=True)
            self.status(f"System direct didn't see your key presses ({name}), so the simulator went back to "
                        "Panda3D by position.", error=True, seconds=20)
            self.keys_tab.build()
            return
        for n in keymap.DIRECT_NAMES:
            held_keys[n] = 1 if n in held else 0
        for n in held - self._direct_prev:              # a new press: the Keys tab may be waiting for one
            if self.keys_tab.capturing:
                self.keys_tab.on_key(n)
        self._direct_prev = held

    def frame(self):
        fit_ui()                  # window resized: scale the buttons and panels with it
        tick_tooltips()           # Ctrl held over a control: show what it does
        self.menubar.tick()
        set_text(self.menu_status, self._menu_status_text())
        self._focus_guard()
        self._direct_tick()
        over_ui = self.over_ui()
        self.cam.enabled_input = not self.drag
        self.cam.update(over_ui)
        if self.rp:
            self.replay_frame()
            self.plugins.tick(time.dt)
            self.hud_timer -= time.dt
            if self.hud_timer <= 0:
                self.hud_timer = 0.1
                self.update_hud()                # only counts down the status line while replaying
            return
        self.update_drag()
        if self.mode != "editor" and not self.paused:
            self.read_gamepad()
            self.plugins.emit("gamepad", self.gamepad1, self.gamepad2)
            plugin_step = self.plugins.wants("step")
            # catch up on slow frames (down to ~4 FPS) so the simulated clock keeps real time;
            # only longer hiccups (loading a file, a dialog) are skipped
            frame_dt = min(time.dt, 0.25)
            self.acc += frame_dt * self.speed
            steps = 0
            max_steps = int(0.25 / DT * self.speed) + 2
            cam_period = self.robot_cam.frame_period()      # the camera picture is in use: one picture per
            slow_pc = time.dt > 1.0 / TARGET_FPS * 1.25     # camera frame at most, so none is skipped ...
            if cam_period and not slow_pc:                  # ... unless the PC can't draw 30 fps: then the camera
                max_steps = min(max_steps, max(1, int(round(cam_period / DT))))   # skips pictures, not real time
            t_wall = time_mod.perf_counter()
            # keep the screen at 30+ fps: the physics only gets the time left after drawing the last frame.
            # But a PC that can't draw 30 fps anyway would then get almost no physics (slow motion): there the
            # physics may take as long as the drawing, so the robot keeps its real speed (a few fps less).
            other = max(0.0, time.dt - self._last_sim_wall)
            budget = max(0.004, 1.0 / TARGET_FPS - other)
            if other > 1.0 / TARGET_FPS:
                budget = max(budget, min(other, 0.08))
            out_of_time = False
            while self.acc >= DT and steps < max_steps:
                if steps and time_mod.perf_counter() - t_wall > budget:
                    out_of_time = True
                    break
                self.acc -= DT
                steps += 1
                self._step_count += 1
                # the OpMode's loop runs at 60 Hz (a real Control Hub loop takes ~10-20 ms), physics at 120 Hz
                if self.runner and self._step_count % LOOP_EVERY == 0:
                    self.runner.tick()
                lock = getattr(self.runner, "step_lock", None)     # Java code still busy: take turns with it
                if lock is not None:
                    with lock:
                        self.world.step(DT)
                        if plugin_step:
                            self.plugins.emit("step", DT)
                else:
                    self.world.step(DT)
                    if plugin_step:
                        self.plugins.emit("step", DT)
                self.match.step(DT)
            self._last_sim_wall = time_mod.perf_counter() - t_wall
            if steps == max_steps or out_of_time:
                self.acc = min(self.acc, DT) if (cam_period or out_of_time) else 0.0   # the rest is dropped: slow motion
            if steps:
                ex = self.overlay_extra()                    # once per frame: the replay keeps the same data
                self.replay.record(self.world, lambda: ex)
                gp = self._ghost_xy(ex)
                self.overlay.add_trail((self.robot.x, self.robot.y), gp)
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
        share_camera_position()
        self.robot_cam.update(time.dt)
        self.bench.update(time.dt)
        self.const_tab.tick()
        self.draw_overlays_live()
        self.plugins.tick(time.dt)
        self._extra = None
        self._count_fps()
        self._drive_hint()
        self.hud_timer -= time.dt
        if self.hud_timer <= 0:
            self.hud_timer = 0.1
            self.update_hud()
            self.replay.hud = {"timer": self.timer_text.text, "red": self.score_red.text,
                               "blue": self.score_blue.text, "bred": self.breakdown_red.text,
                               "bblue": self.breakdown_blue.text, "runner": self.runner_text.text,
                               "telemetry": self.telemetry_text.text, "events": self.events_text.text}
            if self.tuner:
                self.tuner_tick()
            self._ov_info()

    # ================================================================== shot tuner
    def _launcher(self):
        return next((c for c in self.robot.components if c["type"] == "launcher"), None)

    def toggle_tuner(self):
        if self.tuner:
            self.tuner["group"].clear()
            self.tuner = None
            self.tuner_btn.color = BTN
            self.show_side()
            return
        if self.mode in ("editor", "test") or self.rp:
            self.status("Open the shot tuner in Sandbox or Match mode")
            return
        c = self._launcher()
        if c is None:
            self.status("This robot has no launcher (add one in the Robot Editor)", error=True)
            return
        self.side_tab = "main"
        g = Group()
        a = UI_ASPECT
        XR = a / 2 - 0.36
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        label(g, "SHOT TUNER", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        button(g, "x", XR + 0.305, y + 0.002, 0.03, 0.028, on_click=self.toggle_tuner, col=BTN_STOP)
        y -= 0.035
        info = label(g, "", x, y, 0.6, color.rgb(0.8, 0.85, 0.9))
        y -= 0.075
        aim = Cycle(g, x, y, 0.32, ["turn to the target", "keep robot heading"], "turn to the target",
                    lambda v: self._tuner_dirty(), prefix="Aim: ")
        y -= 0.045
        result = label(g, "", x, y, 0.72, color.rgb(0.6, 1, 0.6))
        y -= 0.095
        label(g, "Test speed (ticks/s)", x, y - 0.004, 0.7)
        tps_text = label(g, "", x + 0.18, y - 0.004, 0.75, color.rgb(0.6, 0.9, 1))
        button(g, "-", x + 0.25, y, 0.034, 0.026, lambda: self._tuner_bump(-1), text_size=0.9)
        button(g, "+", x + 0.289, y, 0.034, 0.026, lambda: self._tuner_bump(+1), text_size=0.9)
        y -= 0.04
        button(g, "Fire test shot", x, y, 0.155, 0.034, on_click=self.tuner_fire, col=BTN_GO)
        button(g, "Use best speed", x + 0.165, y, 0.155, 0.034, on_click=self._tuner_use_best)
        y -= 0.045
        button(g, "Make distance table (copy + save)", x, y, 0.32, 0.034, on_click=self.tuner_table, col=BTN_ON)
        y -= 0.045
        table = label(g, "", x, y, 0.56, color.rgb(0.9, 0.95, 1))
        self.tuner = {"group": g, "info": info, "aim": aim, "result": result, "tps_text": tps_text,
                      "table": table, "tps": None, "key": None, "scan": None, "shot": None, "comp": c}
        self.tuner_btn.color = BTN_ON
        self.show_side()
        self.tuner_tick()
        self.status("Shot tuner: move the robot (drag it) and watch which flywheel speeds score from there", seconds=9)

    def _tuner_dirty(self):
        if self.tuner:
            self.tuner["key"] = None
            self.tuner_tick()

    def _tuner_bump(self, sgn):
        t = self.tuner
        mx = shot_tuner.motor_max_tps(self.robot, t["comp"]) or 2800.0
        t["tps"] = max(0.0, min(mx, (t["tps"] or 0.0) + sgn * 10.0 * (4.0 if held_keys["shift"] else 1.0)))
        t["tps_text"].text = f"{t['tps']:.0f}"

    def _tuner_use_best(self):
        t = self.tuner
        if t and t["scan"] and t["scan"]["best"] is not None:
            t["tps"] = float(t["scan"]["best"])
            t["tps_text"].text = f"{t['tps']:.0f}"

    def tuner_tick(self):
        """Re-scan when the robot moved (called 10x per second while the panel is open)."""
        t = self.tuner
        r, c = self.robot, t["comp"]
        aim = t["aim"].value == "turn to the target"
        h = self.world.hives[r.alliance]
        key = (round(r.x, 1), round(r.y, 1), round(r.th, 3), aim, h.up_side, c.get("pitch"),
               c.get("max_speed"), tuple(c.get("pos", ())))
        if key != t["key"] and h.tipping == 0:
            t["key"] = key
            sc = shot_tuner.scan(self.world, r, c, aim=aim)
            t["scan"] = sc
            cell = "audience-side" if h.up_side < 0 else "far-side"
            t["info"].text = (f"{c.get('name')}: {sc['pitch_deg']:.0f} deg, leaves {sc['launch_z']:.1f} in high\n"
                              f"top speed {sc['max_tps']:.0f} ticks/s = "
                              f"{shot_tuner.speed_for_tps(r, c, sc['max_tps']):.0f} in/s\n"
                              f"Target: {r.alliance.upper()} HIVE, {cell} cell")
            t["result"].text = (f"Robot {sc['dist_ft']:.2f} ft from the opening\n"
                                + "\n".join(textwrap.wrap(shot_tuner.tps_text(sc), 34)))
            if t["tps"] is None:
                t["tps"] = float(sc["best"] or 1000)
                t["tps_text"].text = f"{t['tps']:.0f}"
        # result of the last test shot
        sh = t["shot"]
        if sh:
            st = int(self.world.state[sh["b"]]) if sh["b"] < self.world.n else -1
            if st == 2:                                   # IN_CELL
                self.status(f"Test shot at {sh['tps']:.0f} ticks/s: SCORED", seconds=6)
                t["shot"] = None
            elif self.world.time - sh["t"] > 2.5:
                last = next((x for x in reversed(self.recorder.shots) if x["t"] >= round(sh["t"], 2) - 0.02), None)
                txt = ((last or {}).get("miss") or {}).get("text", "")
                why = f" - {txt}" if txt and txt != "hit" else ""
                self.status(f"Test shot at {sh['tps']:.0f} ticks/s: missed{why}", seconds=10)
                t["shot"] = None

    def tuner_fire(self):
        t = self.tuner
        if self.match.running:
            self.status("Not during a match (use Sandbox)")
            return
        r, c = self.robot, t["comp"]
        if t["aim"].value == "turn to the target":
            r.th = shot_tuner.aim_heading(self.world, r, c)
            r.w = 0.0
        b = self.world.test_fire(r, c, t["tps"] or 0.0)
        self.field_view.sync_balls(force=True)
        t["shot"] = {"b": b, "t": self.world.time, "tps": t["tps"] or 0.0}
        t["key"] = None
        if self.paused:
            self.status("Unpause (P) to see the test shot fly")

    def tuner_table(self):
        t = self.tuner
        r, c = self.robot, t["comp"]
        rows, ang = shot_tuner.table(self.world, r, c)
        if not rows:
            self.status("No room for a table here", error=True)
            return
        txt = shot_tuner.table_text(rows, c, r.cfg.get("name", "robot"))
        lines = ["dist ft   lowest  BEST  highest"]
        for d, sc in rows:
            lines.append(f"{d:5.2f}    " + ("   -   no speed scores" if sc["best"] is None else
                                          f"{sc['lo']:5.0f}  {sc['best']:5.0f}  {sc['hi']:5.0f}"))
        t["table"].text = "\n".join(lines[:17])
        folder = os.path.join(self.root_dir, "reports")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, "shot_table_" + time_mod.strftime("%Y%m%d_%H%M%S") + ".txt")
        with open(path, "w", encoding="utf-8") as f:
            f.write(txt + "\n")
        from . import dialogs
        copied = dialogs.copy_text(txt)
        self.status(f"Table saved: reports/{os.path.basename(path)}" + (" and copied" if copied else ""), seconds=10)

    # ================================================================== replay
    def _rec(self):
        """The recording being played: the live one, or one opened from a file."""
        return self.rp["rec"] if self.rp else self.replay

    def toggle_replay(self):
        if self.rp:
            self._close_replay()
            return
        if len(self.replay.frames) < 2:
            self.status("Nothing recorded yet - pick a saved replay to open (or run an OpMode / a match first)")
            self.open_replay()
            return
        self._open_player(self.replay, None)

    def _open_player(self, rec, meta):
        if self.tuner:
            self.toggle_tuner()
        self.end_drag()
        views = None
        if meta is not None:                          # a replay from a file: its own robots
            views = []
            for rm in meta.get("robots", []):
                try:
                    rb = Robot(copy.deepcopy(rm["cfg"]), rm.get("alliance", "red"))
                    rb.id = int(rm["id"])
                    rb.dummy = bool(rm.get("dummy"))
                    views.append(RobotView(rb))
                except Exception:
                    pass
            for v in self.robot_views:
                v.root.enabled = False
        self.rp = {"t": rec.times[0], "playing": False, "rec": rec, "views": views, "meta": meta}
        self.replay_bar.show(True)
        self.replay_btn.color = BTN_ON
        self._rp_show()
        what = "" if meta is None else f" from {meta.get('_file', 'file')}"
        self.status(f"REPLAY{what}: Space play/pause, arrows step, drag the bar to scrub, Esc to exit "
                    "(the live simulation waits)", seconds=10)

    def _close_replay(self):
        if self.rp.get("export"):
            self._export_end(ok=False)
        for v in self.rp.get("views") or []:
            v.destroy()
        self.rp = None
        self.replay_bar.show(False)
        self.replay_btn.color = BTN
        for v in self.robot_views:
            v.root.enabled = True
        self.field_view.sync_balls(force=True)
        self.hud_timer = 0.0
        self.status("Back to the live simulation" + ("  (paused)" if self.paused else ""))

    def save_replay(self):
        rec = self._rec()
        if len(rec.frames) < 2:
            self.status("Nothing to save yet")
            return
        from . import dialogs
        folder = os.path.join(self.root_dir, "reports")
        os.makedirs(folder, exist_ok=True)
        name = "replay_" + time_mod.strftime("%Y%m%d_%H%M%S") + REPLAY_EXT
        path = dialogs.save_file("Save replay", os.path.join(folder, name), ext=REPLAY_EXT,
                                 filetypes=(("Simulator replay", "*" + REPLAY_EXT),))
        if not path:
            return
        if self.rp and self.rp.get("meta") is not None:      # re-saving an opened file: keep its robots
            robots, info = self.rp["meta"].get("robots", []), self.rp["meta"].get("info", {})
        else:
            robots = [{"id": r.id, "alliance": r.alliance, "dummy": bool(r.dummy),
                       "name": r.cfg.get("name", "robot"), "cfg": r.cfg} for r in self.world.robots]
            info = {"saved": time_mod.strftime("%Y-%m-%d %H:%M:%S"), "mode": self.mode,
                    "opmode": self.runner.name if self.runner else None}
        try:
            rec.save(path, robots, info)
        except Exception as ex:
            self.status(f"Could not save the replay: {ex}", error=True)
            return
        mb = os.path.getsize(path) / 1e6
        self.status(f"Replay saved: {path}  ({mb:.1f} MB) - open it with Replay > Open", seconds=12)

    def open_replay(self):
        from . import dialogs
        path = dialogs.open_file("Open a replay", [("Simulator replay", "*" + REPLAY_EXT), ("All files", "*.*")],
                                 initialdir=os.path.join(self.root_dir, "reports"))
        if not path:
            return
        try:
            rec, meta = ReplayRecorder.load(path)
        except Exception as ex:
            self.status(f"Could not open the replay: {ex}", error=True)
            return
        if len(rec.frames) < 2:
            self.status("That replay is empty", error=True)
            return
        meta["_file"] = os.path.basename(path)
        if self.rp:
            self._close_replay()
        self._open_player(rec, meta)

    def replay_play(self):
        if not self.rp:
            return
        rec = self._rec()
        if not self.rp["playing"] and self.rp["t"] >= rec.times[-1] - 1e-6:
            self.rp["t"] = rec.times[0]                   # at the end: play from the start
        self.rp["playing"] = not self.rp["playing"]

    def replay_step(self, n):
        if not self.rp:
            return
        rec = self._rec()
        self.rp["playing"] = False
        i = rec.index_at(self.rp["t"]) + n
        i = max(0, min(len(rec.times) - 1, i))
        self.rp["t"] = rec.times[i]
        self._rp_show()

    def replay_seek(self, t, absolute=False):
        if not self.rp:
            return
        rec = self._rec()
        t0, t1 = rec.times[0], rec.times[-1]
        self.rp["t"] = max(t0, min(t1, t if absolute is False else t0 + t))
        self._rp_show()

    def _replay_slider(self):
        if not self.rp or not self.rp_slider.knob.dragging:
            return                                   # only the user dragging the bar seeks
        rec = self._rec()
        t0, t1 = rec.times[0], rec.times[-1]
        t = t0 + self.rp_slider.value * (t1 - t0)
        if abs(t - self.rp["t"]) > 1e-3:
            self.rp["playing"] = False
            self.rp["t"] = t
            self._rp_show(move_slider=False)

    # ------------------------------------------------------------ MP4 export
    def export_mp4(self):
        if not self.rp or self.rp.get("export"):
            return
        try:
            import imageio_ffmpeg
        except ImportError:
            self.status("MP4 export needs the imageio-ffmpeg package: start the simulator with run.bat / run.sh "
                        "once (it installs it), or run: pip install imageio-ffmpeg", error=True, seconds=12)
            return
        from . import dialogs
        folder = os.path.join(self.root_dir, "reports")
        os.makedirs(folder, exist_ok=True)
        path = dialogs.save_file("Export replay as MP4", os.path.join(folder, "replay_" + time_mod.strftime(
            "%Y%m%d_%H%M%S") + ".mp4"), ext=".mp4", filetypes=(("MP4 video", "*.mp4"),))
        if not path:
            return
        rec = self._rec()
        speed = float(self.rp_speed.value.rstrip("x"))
        fps = 30.0
        t0, t1 = rec.times[0], rec.times[-1]
        n = int((t1 - t0) / speed * fps) + 1
        self.rp["playing"] = False
        self.rp["export"] = {"path": path, "fps": fps, "speed": speed, "t0": t0, "n": n, "i": 0,
                             "lag": [], "step": 0, "writer": None, "size": None, "title": window.title,
                             "ffmpeg": imageio_ffmpeg}
        self.replay_bar.show(False)
        self.status_label.enabled = False

    def _export_step(self):
        """One picture per rendered frame. A frame set up now is on screen 2 frames later, so each
        grab takes the frame shown 2 steps before."""
        ex = self.rp["export"]
        step = ex["step"]
        if ex["lag"] and ex["lag"][0] <= step - 2:
            ex["lag"].pop(0)
            self._export_grab(ex)
        if ex["i"] < ex["n"]:
            self.rp["t"] = ex["t0"] + ex["i"] * ex["speed"] / ex["fps"]
            self._rp_show()
            ex["lag"].append(step)
            ex["i"] += 1
            window.title = f"Exporting MP4... {100 * ex['i'] / ex['n']:.0f}%   (Esc cancels)"
        elif not ex["lag"]:
            self._export_end(ok=True)
            return
        ex["step"] = step + 1

    def _export_grab(self, ex):
        import builtins
        import numpy as np
        tex = builtins.base.win.getScreenshot()
        if tex is None:
            return
        w, h = tex.getXSize(), tex.getYSize()
        img = np.frombuffer(bytes(tex.getRamImageAs("RGB")), dtype=np.uint8).reshape(h, w, 3)[::-1]
        if ex["writer"] is None:
            ex["size"] = (w - w % 2, h - h % 2)
            ex["writer"] = ex["ffmpeg"].write_frames(ex["path"], ex["size"], fps=ex["fps"], codec="libx264",
                                                    quality=8, macro_block_size=2)
            ex["writer"].send(None)
        W, H = ex["size"]
        if (w, h) != (W, H):                           # window resized mid-export: crop / pad
            out = np.zeros((H, W, 3), dtype=np.uint8)
            out[:min(h, H), :min(w, W)] = img[:H, :W]
            img = out
        ex["writer"].send(np.ascontiguousarray(img[:H, :W]).tobytes())

    def _export_end(self, ok):
        ex = self.rp.pop("export")
        window.title = ex["title"]
        self.replay_bar.show(True)
        self.status_label.enabled = True
        if ex["writer"] is not None:
            try:
                ex["writer"].close()
            except Exception:
                ok = False
        if ok and os.path.exists(ex["path"]):
            mb = os.path.getsize(ex["path"]) / 1e6
            self.status(f"Video saved: {ex['path']}  ({mb:.1f} MB)", seconds=12)
        else:
            try:
                os.remove(ex["path"])
            except OSError:
                pass
            self.status("MP4 export cancelled")
        self._rp_show()

    def replay_frame(self):
        rp = self.rp
        rec = self._rec()
        if rp.get("export"):
            try:
                self._export_step()
            except Exception as ex:
                self.rp["export"]["writer"] = None
                self._export_end(ok=False)
                self.status(f"MP4 export failed: {ex}", error=True, seconds=12)
            return
        if rp["playing"]:
            rp["t"] += time.dt * float(self.rp_speed.value.rstrip("x"))
            if rp["t"] >= rec.times[-1]:
                rp["t"] = rec.times[-1]
                rp["playing"] = False
            self._rp_show()
        self.rp_play_btn.text = "Pause" if rp["playing"] else "Play"

    def _rp_show(self, move_slider=True):
        rec = self._rec()
        idx = rec.index_at(self.rp["t"])
        f = rec.frames[idx]
        self.field_view.show_frame(f)
        self.draw_overlays_replay(rec, idx)
        poses = {i: (x, y, th) for i, x, y, th in f.robots}
        for v in self.rp.get("views") or self.robot_views:
            p = poses.get(v.robot.id)
            if p:
                v.show_pose(*p)
            else:
                v.show_pose(0, 0, 0, visible=False)
        h = f.hud
        if h:
            self.timer_text.text = "REPLAY  " + h.get("timer", "")
            self.score_red.text, self.score_blue.text = h.get("red", ""), h.get("blue", "")
            self.breakdown_red.text, self.breakdown_blue.text = h.get("bred", ""), h.get("bblue", "")
            self.runner_text.text = h.get("runner", "")
            self.telemetry_text.text = h.get("telemetry", "")
            self.events_text.text = h.get("events", "")
        t0, t1 = rec.times[0], rec.times[-1]
        self.rp_time.text = f"{f.t - t0:6.2f} / {t1 - t0:.2f} s"
        if move_slider:
            self.rp_slider.value = (f.t - t0) / max(1e-6, t1 - t0)

    # ================================================================== reports
    def new_report(self):
        """Start a fresh run report (and a fresh replay recording and path trail)."""
        self.recorder.clear()
        self.replay.clear()
        self.overlay.clear_trail()
        self._gt_last = None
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
            with open(md, "a", encoding="utf-8") as f:        # this PC, the controls and the drive (other PCs)
                f.write(self._diagnostics_md())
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

    def _check_renderer(self):
        """Warn when the computer draws without a graphics driver (software OpenGL: everything is slow)."""
        import builtins
        try:
            gsg = builtins.base.win.getGsg()
            name = f"{gsg.getDriverVendor()} {gsg.getDriverRenderer()}"
        except Exception:
            return False
        soft = any(w in name.lower() for w in ("llvmpipe", "softpipe", "software", "swrast", "gdi generic",
                                               "microsoft basic render"))
        if soft:
            self.status(f"This computer draws without a graphics driver ({name.strip()}), so the simulator is slow. "
                        "Install your graphics card's driver (on Linux: the mesa / vulkan driver for it).",
                        error=True, seconds=30)
        return soft

    def _spin_check(self, running):
        """W held alone (keyboard says: straight ahead) but the robot turns: say what turns it."""
        from ursina import held_keys
        b = self.key_binds
        only_w = held_keys[b.get("ls_up", "w")] and not any(
            held_keys[b.get(c, "")] for c in ("ls_left", "ls_right", "rs_left", "rs_right", "ls_down"))
        now = time_mod.perf_counter()
        if not (running and only_w and abs(self.robot.w) > math.radians(15)):
            self._spin_since = None
            return
        if self._spin_since is None:
            self._spin_since = now
            return
        if now - self._spin_since < 0.8 or now - getattr(self, "_spin_hint_t", 0) < 15:
            return
        self._spin_hint_t = now
        pad = getattr(self, "_pad_axes", {}) or {}
        drift = {k: v for k, v in pad.items() if "stick" in k and abs(v) > 0.05}
        weak = {n: m.power_limit for n, m in self.robot.motors.items() if m.is_drive and m.power_limit < 0.999}
        if drift and self.use_gamepads:
            what = ", ".join(f"{k.replace('_', ' ')} {v:+.2f}" for k, v in drift.items())
            self.status(f"The robot turns because a gamepad stick is not at rest ({what}). Nobody touching it? "
                        "Keys tab > Gamepads: off.", error=True, seconds=15)
        elif weak:
            what = ", ".join(f"{n} {v * 100:.0f} %" for n, v in weak.items())
            self.status(f"The robot curves because a drive motor has a lower Max power ({what}). Robot Editor > "
                        "Motors > Max power 100 % to fix it (or keep it to practice with a weak motor).",
                        error=True, seconds=15)
        else:
            self.status("The robot turns while only W is held: check that nothing else is pressed (Keys tab > "
                        "Pressed now) and that your code doesn't turn the robot by itself.", seconds=12)

    def _drive_hint(self):
        """Keyboard driving keys held but no OpMode runs: the robot can't move. Say why (once a while)."""
        r = self.runner
        running = r is not None and r.state == "running"
        self._spin_check(running)
        g = self.gamepad1 if self.keys_target in ("GP1", "Both") else self.gamepad2
        moving = any(abs(getattr(g, f, 0.0) or 0.0) > 0.5 for f in ("left_stick_x", "left_stick_y", "right_stick_x"))
        now = time_mod.perf_counter()
        if moving and not running and self.mode in ("sandbox", "test") and now - getattr(self, "_hint_t", 0) > 8:
            self._hint_t = now
            what = "INIT then START" if r is None or r.state != "init" else "START"
            self.status(f"The keys work, but no OpMode is running: pick a TeleOp in the left panel and press {what}. "
                        "The keyboard is a gamepad for your code; it only drives the robot through it.", seconds=8)

    def _count_fps(self):
        self._fps_n += 1
        now = time_mod.perf_counter()
        if now - self._fps_t >= 0.5:
            fps = self._fps_n / (now - self._fps_t)
            self._fps_n, self._fps_t = 0, now
            txt = f"{fps:.0f} fps" + (f", simulation {self.sim_rate:.1f}x speed" if self.sim_rate < 0.9 else "")
            if self.software_gl:
                txt += " (no graphics driver)"
            self.fps_label.text = txt
            self.fps_label.color = (color.rgb(1, 0.5, 0.45) if fps < 30 else color.rgb(0.7, 0.72, 0.76))

    def _diag_sample(self):
        """10x a second: what the controls said and what the robot did (for the report's diagnostics)."""
        from collections import deque
        from ursina import held_keys
        if not hasattr(self, "_diag"):
            self._diag = deque(maxlen=80)
        r = self.robot
        g = self.gamepad1
        keys = [n for c, n, _f, _v in keymap.CONTROLS if held_keys[self.key_binds.get(c, "")]]
        pad = {k: round(v, 2) for k, v in (getattr(self, "_pad_axes", {}) or {}).items() if abs(v) > 0.02}
        gp = {f: round(getattr(g, f, 0.0) or 0.0, 2) for f in ("left_stick_x", "left_stick_y", "right_stick_x",
                                                                "right_stick_y")}
        wheels = {}
        for key in ("front_left", "front_right", "back_left", "back_right"):
            n = r.drive_names.get(key)
            m = r.motors.get(n) if n else None
            if m:
                wheels[n] = (round(m.power, 2), round(m.output(), 2))
        self._diag.append({"t": round(self.world.time, 1), "keys": keys, "pad": pad,
                           "gp": {k: v for k, v in gp.items() if v}, "wheels": wheels,
                           "turn": round(math.degrees(r.w)), "speed": round(math.hypot(r.vx, r.vy))})

    def _diagnostics_md(self):
        """The report's last section: this computer, the controls and the robot's drive, to find out why a robot
        behaves differently on another PC."""
        import platform
        import subprocess
        L = ["", "## Computer and controls (diagnostics)", ""]
        try:
            rev = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=self.root_dir, capture_output=True,
                                 text=True, timeout=5, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout.strip()
        except Exception:
            rev = ""
        import builtins
        try:
            gsg = builtins.base.win.getGsg()
            gl = f"{gsg.getDriverVendor()} {gsg.getDriverRenderer()}"
        except Exception:
            gl = "?"
        L += [f"- Simulator version: {rev or 'unknown (not a git checkout)'}",
              f"- System: {platform.platform()}, Python {platform.python_version()}",
              f"- Graphics: {gl}{' (SOFTWARE rendering)' if self.software_gl else ''}",
              f"- Speed: {self.fps_label.text or '?'}; simulation {self.sim_rate:.2f}x real time",
              f"- Keyboard: reader **{self.reader_choice}** (letters by {self.key_reader.mode})"
              + (f", direct: {self.direct_keys.name}" if self.direct_keys else "")
              + f"; window focus {'used' if self.focus_trust else 'NOT trusted (wrong reports)'}"
              + f"; keyboard = gamepad {self.keys_target}"]
        changed = {c: v for c, v in self.key_binds.items() if keymap.DEFAULT_BINDS.get(c) != v}
        L.append("- Key bindings: " + ("defaults" if not changed else
                                       ", ".join(f"{c}={v}" for c, v in changed.items())))
        pads = keymap.gamepad_info()
        L.append(f"- Gamepads: {'on' if self.use_gamepads else 'OFF'}; found " + (
            "; ".join(f"{n} (L {v['left stick x']:+.2f} {v['left stick y']:+.2f}, R {v['right stick x']:+.2f} "
                      f"{v['right stick y']:+.2f})" for n, v in pads) if pads else "none"))
        r = self.robot
        L.append(f"- Robot: {os.path.basename(self.config_path)}, drive {r.drive_type}, mirrored side "
                 f"{r.mirrored_side}, weight {r.mass / 0.4536:.0f} lb, battery {getattr(r, 'v_batt', 0):.2f} V")
        for key in ("front_left", "front_right", "back_left", "back_right"):
            n = r.drive_names.get(key)
            m = r.motors.get(n) if n else None
            if m:
                L.append(f"  - {key}: `{n}` max power {m.power_limit * 100:.0f} %, mounted "
                         f"{'normal' if m.mount == 1 else 'reversed'}, code direction "
                         f"{'REVERSE' if m.direction < 0 else 'FORWARD'}, mode {m.mode}")
        L.append(f"- OpMode: {self.runner.name if self.runner else 'none'} "
                 f"({self.runner.state if self.runner else '-'})")
        rows = list(getattr(self, "_diag", []))[-60:]
        if rows:
            L += ["", "Last seconds (10 per second): keyboard controls held, the gamepad's own sticks, what gamepad 1 "
                  "gave the code, the wheel powers the code set (power / after Max power and mounting), and the "
                  "robot's turn rate and speed.", "",
                  "| t (s) | keys held | gamepad sticks | gamepad 1 to the code | wheels: set / applied | turn deg/s | in/s |",
                  "|---|---|---|---|---|---|---|"]
            for s in rows:
                L.append(f"| {s['t']} | {', '.join(s['keys']) or '-'} | {s['pad'] or '-'} | {s['gp'] or '-'} | "
                         + ", ".join(f"{n} {a:+.2f}/{b:+.2f}" for n, (a, b) in s["wheels"].items())
                         + f" | {s['turn']} | {s['speed']} |")
        return "\n".join(L) + "\n"

    def update_hud(self):
        self._diag_sample()
        if getattr(self, "key_test", False):
            self.status(self.key_reader.test_text(), seconds=0.5)
        self.keys_tab.tick()
        ttl = getattr(self, "_status_ttl", 0)
        if ttl > 0:
            self._status_ttl = ttl - 0.1
            if self._status_ttl <= 0:
                set_text(self.status_label, "")
        if self.rp:
            return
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
        set_text(self.timer_text, txt)
        s = m.score()
        set_text(self.score_red, f"RED {s['red']['total']}")
        set_text(self.score_blue, f"BLUE {s['blue']['total']}")
        for al, lbl in (("red", self.breakdown_red), ("blue", self.breakdown_blue)):
            items = s[al]["items"]
            lines = [f"{k}: {v}" for k, v in items.items() if v or k.startswith("HIVE")]
            lines.append(f"tips: {s[al]['tips']}")
            if s[al]["rp"]:
                lines.append("RP: " + ", ".join(s[al]["rp"]))
            if self.mode == "match" and m.running:
                lines.append(f"NECTAR left: {len(self.world.staged[al])}")
            set_text(lbl, "\n".join(lines))
        # runner
        r = self.runner
        if r:
            t = (self.world.time - r.start_time) if r.start_time is not None else 0.0
            st = {"init": "INIT (press START)", "running": f"RUNNING {t:5.1f}s", "stopped": "STOPPED",
                  "finished": "FINISHED"}[r.state]
            set_text(self.runner_text, f"{r.name}: {st}")
            set_text(self.telemetry_text, "\n".join(r.telemetry.lines[-16:]))
        else:
            set_text(self.runner_text, "No OpMode running")
            set_text(self.telemetry_text, "")
        set_text(self.error_label, self.error_text)
        self.error_label.color = (color.rgb(1, 0.85, 0.4) if self.error_text.startswith("Note:")
                                  else color.rgb(1, 0.45, 0.45))
        lines = []
        for t, e in self.world.events[-9:]:          # wrap long events (fouls) to the panel width
            parts = textwrap.wrap(e, 38) or [""]
            lines.append(f"{t:5.1f}s  {parts[0]}")
            lines.extend("        " + p for p in parts[1:])
        set_text(self.events_text, "\n".join(lines[-12:]))
