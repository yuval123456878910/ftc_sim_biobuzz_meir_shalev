"""Test bench: check the robot part by part, like on the pit table.

Motors  - spin every motor / servo by hand, put the robot on blocks, check each wheel's direction.
Buttons - press gamepad buttons by clicking them, or let the bench press every button of your TeleOp one by one
          and list what each one moved.
Intake  - drop balls right in front of the intake to see if the intake picks them up.
Camera  - the picture the robot's camera takes (rendered from where it is mounted), the AprilTags found IN that
          picture, and test tags you can place in front of the camera.
"""
import math
import os
import textwrap
import time as time_mod

from panda3d.core import Texture as PandaTexture
from ursina import Entity, Texture, camera, color, window

from sim import geometry as G
from sim import tag_detect
from sim.world import FREE, GONE

from . import dialogs
from .scene import tag_entity
from .widgets import BTN, BTN_GO, BTN_ON, BTN_STOP, UI_ASPECT, Cycle, Group, button, label, panel, ui_root

TABS = (("motors", "Motors"), ("buttons", "Buttons"), ("intake", "Intake"), ("camera", "Camera"))
WHEELS = (("front_left", "front left"), ("front_right", "front right"), ("back_left", "back left"),
          ("back_right", "back right"))
# gamepad controls: (key, short label, field, value)
CONTROLS = [
    ("a", "A", "a", 1), ("b", "B", "b", 1), ("x", "X", "x", 1), ("y", "Y", "y", 1),
    ("lb", "LB", "left_bumper", 1), ("rb", "RB", "right_bumper", 1),
    ("lt", "LT", "left_trigger", 1.0), ("rt", "RT", "right_trigger", 1.0),
    ("up", "Up", "dpad_up", 1), ("down", "Down", "dpad_down", 1), ("left", "Left", "dpad_left", 1),
    ("right", "Right", "dpad_right", 1),
    ("start", "Start", "start", 1), ("back", "Back", "back", 1), ("ls", "LS btn", "left_stick_button", 1),
    ("rs", "RS btn", "right_stick_button", 1),
    ("lu", "L up", "left_stick_y", -1.0), ("ld", "L down", "left_stick_y", 1.0),
    ("ll", "L left", "left_stick_x", -1.0), ("lr", "L right", "left_stick_x", 1.0),
    ("ru", "R up", "right_stick_y", -1.0), ("rd", "R down", "right_stick_y", 1.0),
    ("rl", "R left", "right_stick_x", -1.0), ("rr", "R right", "right_stick_x", 1.0),
]
KIND_NAMES = {"pollen": G.POLLEN, "red nectar": G.RED_NECTAR, "blue nectar": G.BLUE_NECTAR}
TAG_IDS = list(range(30, 46)) + [0, 1, 2, 3, 100, 200]
TAG_DIST = [12, 24, 36, 48, 72, 96]
SWEEP_SETTLE, SWEEP_HOLD, SWEEP_AFTER = 0.5, 0.8, 0.5


class TestBench:
    def __init__(self, app):
        self.app = app
        self.group = Group()
        self.tab = "motors"
        self.open_ = False
        self.power = 0.5
        self.held = {}                   # motor/servo name -> value set by hand
        self.pressed = {}                # (gamepad 1|2, control key) -> True while "held" by a click
        self.gp = 1
        self.ball_kind = "pollen"
        self.spawned = []                # ball indices the bench put on the field
        self.tag_id = 33
        self.tag_dist = 24
        self.tag_entities = []
        self.cam_name = None
        self.job = None                  # running automatic check (wheel check / button sweep)
        self.results = ""
        self._t = 0.0
        self._tex = None
        self.dyn = {}

    # ------------------------------------------------------------------ open / close
    def open(self):
        self.open_ = True
        self.build()

    def close(self):
        self.stop_job()
        self.release_all()
        self.app.robot.on_blocks = False
        self.app.robot_cam.want_preview = None
        self.open_ = False
        self.group.clear()

    def set_tab(self, key):
        self.tab = key
        self.build()

    def runner_active(self):
        r = self.app.runner
        return r is not None and r.state in ("init", "running")

    # ------------------------------------------------------------------ UI
    def build(self):
        self.group.clear()
        self.dyn = {}
        self._tex_entity = None
        g = self.group
        a = UI_ASPECT
        XR = a / 2 - 0.36
        panel(g, XR, 0.415, 0.35, 0.78)
        x, y = XR + 0.015, 0.405
        label(g, "TEST BENCH", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        y -= 0.04
        for i, (key, txt) in enumerate(TABS):
            button(g, txt, x + i * 0.081, y, 0.078, 0.03, on_click=lambda k=key: self.set_tab(k),
                   col=BTN_ON if self.tab == key else BTN, text_size=0.66)
        y -= 0.042
        self.app.robot_cam.want_preview = None
        {"motors": self._build_motors, "buttons": self._build_buttons, "intake": self._build_intake,
         "camera": self._build_camera}[self.tab](g, x, y)
        self.refresh()

    def _note(self, g, x, y, key, size=0.6, col=color.rgb(0.8, 0.85, 0.9)):
        self.dyn[key] = label(g, "", x, y, size, col)
        return self.dyn[key]

    # ---- Motors
    def _build_motors(self, g, x, y):
        r = self.app.robot
        button(g, "On blocks: " + ("ON" if getattr(r, "on_blocks", False) else "off"), x, y, 0.155, 0.03,
               on_click=self.toggle_blocks, col=BTN_ON if getattr(r, "on_blocks", False) else BTN, text_size=0.66)
        Cycle(g, x + 0.165, y, 0.155, ["30%", "50%", "100%"], f"{int(self.power * 100)}%",
              lambda v: setattr(self, "power", int(v[:-1]) / 100), h=0.03, prefix="Power ")
        y -= 0.037
        self._note(g, x, y, "motor_note", 0.58, color.rgb(1, 0.8, 0.4))
        y -= 0.03
        drive = {n: k for k, n in r.drive_names.items() if n}
        for name, m in r.motors.items():
            tag = f" ({drive[name].replace('_', ' ')})" if name in drive else ""
            label(g, name + tag, x, y - 0.004, 0.58)
            for i, (txt, v) in enumerate((("Rev", -1), ("Stop", 0), ("Fwd", 1))):
                button(g, txt, x + 0.195 + i * 0.043, y, 0.041, 0.024, on_click=lambda n=name, v=v: self.set_motor(n, v),
                       col=BTN_GO if v > 0 else BTN_STOP if v < 0 else BTN, text_size=0.55)
            y -= 0.024
            self._note(g, x + 0.01, y - 0.002, "m:" + name, 0.52, color.rgb(0.6, 0.9, 1))
            y -= 0.024
        for name, s in r.servos.items():
            label(g, name + (" (CR servo)" if s.continuous else " (servo)"), x, y - 0.004, 0.58)
            opts = (("Rev", -1), ("Stop", 0), ("Fwd", 1)) if s.continuous else (("0", 0.0), ("0.5", 0.5), ("1", 1.0))
            for i, (txt, v) in enumerate(opts):
                button(g, txt, x + 0.195 + i * 0.043, y, 0.041, 0.024, on_click=lambda n=name, v=v: self.set_servo(n, v),
                       text_size=0.55)
            y -= 0.024
            self._note(g, x + 0.01, y - 0.002, "s:" + name, 0.52, color.rgb(0.6, 0.9, 1))
            y -= 0.024
        y -= 0.005
        button(g, "Stop all", x, y, 0.1, 0.03, on_click=self.stop_all, col=BTN_STOP, text_size=0.66)
        button(g, "Check each wheel", x + 0.105, y, 0.215, 0.03, on_click=self.start_wheel_check, col=BTN_GO,
               text_size=0.66)
        y -= 0.038
        self._note(g, x, y, "results", 0.52, color.rgb(0.9, 0.95, 1))

    # ---- Buttons
    def _build_buttons(self, g, x, y):
        Cycle(g, x, y, 0.15, ["1", "2"], str(self.gp), lambda v: (setattr(self, "gp", int(v)), self.build()),
              h=0.03, prefix="Gamepad ")
        button(g, "Release all", x + 0.16, y, 0.16, 0.03, on_click=lambda: (self.release_all(), self.build()),
               text_size=0.66)
        y -= 0.036
        label(g, "Click = press and hold, click again = let go.", x, y, 0.55, color.rgb(0.75, 0.75, 0.78))
        y -= 0.026
        for i, (key, txt, _f, _v) in enumerate(CONTROLS):
            col_i, row_i = i % 4, i // 4
            on = self.pressed.get((self.gp, key), False)
            button(g, txt, x + col_i * 0.081, y - row_i * 0.029, 0.078, 0.026,
                   on_click=lambda k=key: self.toggle_press(k), col=BTN_ON if on else BTN, text_size=0.58)
        y -= 0.029 * ((len(CONTROLS) + 3) // 4) + 0.008
        label(g, "What is moving now:", x, y, 0.6, color.rgb(1, 0.85, 0.3))
        y -= 0.024
        self._note(g, x, y, "outputs", 0.52, color.rgb(0.6, 0.9, 1))
        y -= 0.1
        button(g, "Test every button of my TeleOp", x, y, 0.32, 0.032, on_click=self.start_sweep, col=BTN_GO,
               text_size=0.66)
        y -= 0.04
        self._note(g, x, y, "results", 0.5, color.rgb(0.9, 0.95, 1))

    # ---- Intake
    def _build_intake(self, g, x, y):
        Cycle(g, x, y, 0.2, list(KIND_NAMES), self.ball_kind, lambda v: setattr(self, "ball_kind", v), h=0.03,
              prefix="Ball: ")
        y -= 0.038
        button(g, "Drop 1 ball in the intake", x, y, 0.32, 0.03, on_click=lambda: self.spawn_balls(1, 0),
               col=BTN_GO, text_size=0.66)
        y -= 0.035
        button(g, "Line of 3 balls ahead", x, y, 0.32, 0.03, on_click=lambda: self.spawn_balls(3, 6), text_size=0.66)
        y -= 0.035
        button(g, "Remove test balls", x, y, 0.155, 0.03, on_click=self.clear_balls, col=BTN_STOP, text_size=0.62)
        button(g, "Empty the robot", x + 0.165, y, 0.155, 0.03, on_click=self.empty_robot, col=BTN_STOP,
               text_size=0.62)
        y -= 0.045
        label(g, "Then press your intake button (TeleOp running,\nor the Buttons tab), or spin the intake motor in\n"
                 "the Motors tab. A ball is picked up when it is\nin front of the intake and the motor runs forward.",
              x, y, 0.56, color.rgb(0.75, 0.75, 0.78))
        y -= 0.115
        self._note(g, x, y, "intake", 0.62, color.rgb(0.6, 1, 0.6))

    # ---- Camera
    def _build_camera(self, g, x, y):
        r = self.app.robot
        cams = [c["name"] for c in r.components if c["type"] == "camera"]
        if not cams:
            label(g, "This robot has no camera.\nAdd one in Robot Editor -> Components.", x, y, 0.65)
            return
        if self.cam_name not in cams:
            self.cam_name = cams[0]
        Cycle(g, x, y, 0.32, cams, self.cam_name, lambda v: (setattr(self, "cam_name", v), self.build()), h=0.03,
              prefix="Camera: ")
        y -= 0.036
        w = 0.32
        h = w * 480 / 640
        if not tag_detect.available():
            label(g, "OpenCV is not installed, so there is no camera\npicture. Run run.bat again to install it.",
                  x, y, 0.6, color.rgb(1, 0.5, 0.5))
            y -= h
        else:
            self._tex = PandaTexture("bench camera")
            self._tex.setup2dTexture(640, 480, PandaTexture.T_unsigned_byte, PandaTexture.F_rgb)
            self._tex_entity = g.add(Entity(parent=ui_root(), model="quad", texture=Texture(self._tex),
                                            origin=(-0.5, 0.5), position=(x, y, 0), scale=(w, h)))
            self.app.robot_cam.want_preview = self.cam_name
            y -= h + 0.008
        self._note(g, x, y, "cam_info", 0.52, color.rgb(0.8, 0.85, 0.9))
        y -= 0.033
        rc = self.app.robot_cam
        modes = {"picture always (30+ fps)": "always", "picture while shooting": "while shooting",
                 "geometry only (fastest)": "never"}
        Cycle(g, x, y, 0.32, list(modes), next(k for k, v in modes.items() if v == rc.mode),
              lambda v: setattr(rc, "mode", modes[v]), h=0.026, prefix="Tags: ")
        y -= 0.032
        c = self._cam()
        if c is not None and float(c.get("fps", 0) or 0) > 0:
            # turn the lens by hand while watching the picture, like on the Driver Station stream
            label(g, "Lens focus", x, y - 0.004, 0.6)
            button(g, "-", x + 0.085, y, 0.03, 0.026, on_click=lambda: self.turn_focus(-1), text_size=0.8)
            self._note(g, x + 0.12, y - 0.004, "focus", 0.6, color.white)
            button(g, "+", x + 0.2, y, 0.03, 0.026, on_click=lambda: self.turn_focus(+1), text_size=0.8)
            Cycle(g, x + 0.235, y, 0.085, ["calib", "no calib"],
                  "calib" if c.get("calibration", "installed") == "installed" else "no calib",
                  lambda v, c=c: c.__setitem__("calibration", "installed" if v == "calib" else "not installed"),
                  h=0.026)
            y -= 0.032
        self._note(g, x, y, "dets", 0.55, color.rgb(0.6, 1, 0.6))
        y -= 0.085
        label(g, "Test tag in front of the camera", x, y, 0.62, color.rgb(1, 0.85, 0.3))
        y -= 0.026
        Cycle(g, x, y, 0.155, TAG_IDS, self.tag_id, lambda v: setattr(self, "tag_id", v), h=0.028, prefix="ID ")
        Cycle(g, x + 0.165, y, 0.155, TAG_DIST, self.tag_dist, lambda v: setattr(self, "tag_dist", v), h=0.028,
              prefix="at ", )
        y -= 0.033
        button(g, "Place tag", x, y, 0.155, 0.03, on_click=self.spawn_tag, col=BTN_GO, text_size=0.66)
        button(g, "Remove test tags", x + 0.165, y, 0.155, 0.03, on_click=self.clear_tags, col=BTN_STOP,
               text_size=0.62)

    # ------------------------------------------------------------------ actions: motors
    def toggle_blocks(self):
        r = self.app.robot
        r.on_blocks = not getattr(r, "on_blocks", False)
        self.app.status("Robot on blocks: the wheels spin in the air and the robot stays put" if r.on_blocks
                        else "Robot back on the floor")
        self.build()

    def set_motor(self, name, sgn):
        if self.runner_active():
            self.app.status("Your OpMode is running and controls the motors: STOP it first", error=True)
            return
        m = self.app.robot.motors[name]
        m.mode = "RUN_WITHOUT_ENCODER"
        m.target_velocity = None
        m.direction = 1
        m.power = sgn * self.power
        self.held[name] = m.power

    def set_servo(self, name, v):
        if self.runner_active():
            self.app.status("Your OpMode is running and controls the servos: STOP it first", error=True)
            return
        s = self.app.robot.servos[name]
        if s.continuous:
            s.power = v * self.power
        else:
            s.commanded = v
            s.position = v
        self.held[name] = v

    def stop_all(self):
        r = self.app.robot
        for m in r.motors.values():
            m.power = 0.0
            m.target_velocity = None
        for s in r.servos.values():
            if s.continuous:
                s.power = 0.0
        self.held.clear()
        self.stop_job()

    # ------------------------------------------------------------------ actions: gamepad
    def toggle_press(self, key):
        k = (self.gp, key)
        self.pressed[k] = not self.pressed.get(k, False)
        self.build()

    def release_all(self):
        self.pressed.clear()

    def virtual(self, n):
        """Controls of gamepad n (1 or 2) held by the bench: {field: value}. Merged into the real gamepad
        before it is handed to the robot code, so edge detection (aWasPressed...) works too."""
        press = {k for k, on in self.pressed.items() if on}
        if self.job and self.job.get("press"):
            press.add((self.job["press"][0], self.job["press"][1][0]))
        out = {}
        for gn, key in press:
            if gn == n:
                _k, _t, field, val = next(c for c in CONTROLS if c[0] == key)
                out[field] = val
        return out

    # ------------------------------------------------------------------ actions: intake
    def spawn_balls(self, n, gap):
        r = self.app.robot
        intake = next((c for c in r.components if c["type"] == "intake"), None)
        if intake is None:
            self.app.status("This robot has no intake (add one in the Robot Editor)", error=True)
            return
        (ix, iy, _iz), _d = r.comp_world(intake)
        yaw = r.th + math.radians(intake.get("yaw", 0))
        kind = KIND_NAMES[self.ball_kind]
        rad = G.KIND_RADIUS[kind]
        for i in range(n):
            ahead = rad + 0.5 + (i * (2 * rad + gap) + (8 if gap else 0))
            bx, by = ix + math.cos(yaw) * ahead, iy + math.sin(yaw) * ahead
            lim = G.FIELD_HALF - rad
            b = self.app.world.spawn_ball(kind, max(-lim, min(lim, bx)), max(-lim, min(lim, by)))
            self.spawned.append(b)
        cap = int(intake.get("capacity", 5))
        if len(r.stored) >= cap:
            self.app.status(f"Placed. The robot is already full ({cap} balls): press 'Empty the robot' first",
                            error=True)
        else:
            self.app.status(f"{n} {self.ball_kind} ball(s) in front of the intake")

    def clear_balls(self):
        w = self.app.world
        for b in self.spawned:
            if b < w.n and int(w.state[b]) == FREE:
                w.state[b] = GONE
        self.spawned = []

    def empty_robot(self):
        """Take the balls the robot holds out of play, so the intake has room."""
        r, w = self.app.robot, self.app.world
        for b in list(r.stored):
            w.state[b] = GONE
        r.stored.clear()
        self.app.status("The robot is empty")

    # ------------------------------------------------------------------ actions: camera
    FOCUS_STEPS = [0, 6, 8, 10, 12, 14, 16, 20, 24, 30, 36, 42, 48, 60, 72, 96, 120, 144]

    def turn_focus(self, step):
        c = self._cam()
        if c is None:
            return
        cur = float(c.get("focus_in", 0) or 0)
        steps = self.FOCUS_STEPS
        i = min(range(len(steps)), key=lambda k: abs(steps[k] - cur))
        c["focus_in"] = float(steps[max(0, min(len(steps) - 1, i + step))])

    def _cam(self):
        return self.app.robot.comp(self.cam_name) if self.cam_name else None

    def spawn_tag(self):
        r = self.app.robot
        c = self._cam()
        if c is None:
            return
        from sim.hardware import camera_view
        v = camera_view(self.app.world, r, c)
        p, f, u = v["pos"], v["f"], v["u"]
        d = float(self.tag_dist)
        hit = self.app.world.raycast(p, f, d + 2.0, ignore_robot=r, include_balls=False)
        if hit is not None and hit < d + 2.0:             # a wall or the floor is in the way: put it just before
            d = max(4.0, hit - 2.0)
        pos = tuple(p[i] + f[i] * d for i in range(3))
        if pos[2] < G.APRILTAG_SIZE:
            pos = (pos[0], pos[1], G.APRILTAG_SIZE)
        normal = tuple(-a for a in f)
        self.app.world.test_tags.append((int(self.tag_id), pos, normal))
        self.tag_entities.append(tag_entity(None, int(self.tag_id), pos, normal, u))
        self.app.status(f"Tag {self.tag_id} placed {d:.0f} in in front of {c['name']}, facing it")

    def clear_tags(self):
        from ursina import destroy
        self.app.world.test_tags.clear()
        for e in self.tag_entities:
            destroy(e)
        self.tag_entities = []

    # ------------------------------------------------------------------ automatic checks
    def stop_job(self):
        if self.job:
            self.job = None
            r = self.app.robot
            r.on_blocks = getattr(self, "_blocks_before", False)

    def start_wheel_check(self):
        r = self.app.robot
        if self.runner_active():
            self.app.status("STOP your OpMode first: the wheel check drives the motors itself", error=True)
            return
        wheels = [(k, txt, r.drive_names.get(k)) for k, txt in WHEELS if r.drive_names.get(k)]
        if not wheels:
            self.app.status("No drive motors found", error=True)
            return
        self.stop_all()
        self._blocks_before = getattr(r, "on_blocks", False)
        r.on_blocks = True
        self.job = {"kind": "wheels", "list": wheels, "i": -1, "t": 0.0, "out": [], "start": None}
        self.results = "Checking wheels (robot on blocks)..."

    def start_sweep(self):
        app = self.app
        if not self.runner_active():
            if app.init_opmode("teleop") is None:
                self.app.status("Pick your TeleOp on the left first", error=True)
                return
            app.start_opmode()
        self.release_all()
        r = app.robot
        self._blocks_before = getattr(r, "on_blocks", False)
        r.on_blocks = True                # wheels spin in the air: the robot can't drive into anything
        self.job = {"kind": "sweep", "list": [(n, c) for n in (1, 2) for c in CONTROLS], "i": -1, "phase": "settle",
                    "t": app.world.time + 0.6, "out": [], "home": (r.x, r.y, r.th), "press": None,
                    "name": app.runner.name if app.runner else "TeleOp", "unused": []}
        self.results = "Pressing every button of your TeleOp, one at a time..."

    def _snapshot(self):
        r = self.app.robot
        mot = {n: m.applied for n, m in r.motors.items()}
        srv = {n: (s.power if s.continuous else (s.commanded if s.commanded is not None else s.position))
               for n, s in r.servos.items()}
        return {"m": mot, "s": srv, "pose": (r.x, r.y, r.th), "stored": len(r.stored)}

    @staticmethod
    def _diff(a, b):
        out = []
        for n, v in b["m"].items():
            v0 = a["m"].get(n, 0.0)
            if abs(v - v0) > 0.05:
                out.append(f"{n} {v:+.2f}")
        for n, v in b["s"].items():
            v0 = a["s"].get(n, 0.0)
            if v is not None and v0 is not None and abs(v - v0) > 0.02:
                out.append(f"{n} {v0:.2f} to {v:.2f}")
        return out

    def _motion(self):
        """How the robot would drive right now (it is on blocks during the button test)."""
        r = self.app.robot
        V = r.max_speed or 1.0
        bw = getattr(r, "block_wheels", {})
        fwd, side, tw = r.chassis_from_wheels({k: v / V for k, v in bw.items()})
        turn = math.degrees(tw)
        parts = []
        if abs(fwd) > 5:
            parts.append(f"drives {'forward' if fwd > 0 else 'BACKWARD'} ({abs(fwd):.0f} in/s)")
        if abs(side) > 5:
            parts.append(f"slides {'left' if side > 0 else 'right'} ({abs(side):.0f} in/s)")
        if abs(turn) > 10:
            parts.append(f"turns {'left' if turn > 0 else 'right'} ({abs(turn):.0f} deg/s)")
        return parts

    def _job_step(self):
        job = self.job
        w = self.app.world
        r = self.app.robot
        if job["kind"] == "wheels":
            if job["i"] >= 0 and w.time < job["t"]:
                return
            if job["i"] >= 0:
                key, txt, name = job["list"][job["i"]]
                m = r.motors[name]
                ticks = m.position() - job["start"]
                surf = r.block_wheels.get(key, 0.0) if hasattr(r, "block_wheels") else 0.0
                rolls = "FORWARD" if surf > 0 else "BACKWARD" if surf < 0 else "does NOT turn"
                fix = "" if surf > 0 else ": needs REVERSE" if surf < 0 else ": check it"
                job["out"].append(f"{name}: rolls {rolls}, encoder {ticks:+d}{fix}")
                m.power = 0.0
            job["i"] += 1
            if job["i"] >= len(job["list"]):
                self.results = "Each wheel at + power, direction FORWARD\n(like the REV Hardware Client):\n" + \
                    "\n".join(job["out"]) + "\nWheels that roll BACKWARD need setDirection(REVERSE)\nin your code (TeleOp and autos)."
                self.stop_job()
                return
            key, txt, name = job["list"][job["i"]]
            m = r.motors[name]
            m.direction, m.mode, m.target_velocity = 1, "RUN_WITHOUT_ENCODER", None
            m.power = self.power
            job["start"] = m.position()
            job["t"] = w.time + 0.6
            self.results = f"Spinning {name} ({txt})..."
            return
        # ---- button sweep
        if not self.runner_active():
            self.results = "The TeleOp stopped (crashed or ended) during the test.\n" + "\n".join(job["out"])
            self.stop_job()
            return
        if w.time < job["t"]:
            return
        if job["phase"] == "settle":
            job["i"] += 1
            if job["i"] >= len(job["list"]):
                self._finish_sweep()
                return
            job["a"] = self._snapshot()
            job["press"] = job["list"][job["i"]]
            job["phase"], job["t"] = "hold", w.time + SWEEP_HOLD
            n, c = job["press"]
            self.results = f"Pressing gamepad {n} {c[1]} ({job['i'] + 1}/{len(job['list'])})..."
        elif job["phase"] == "hold":
            job["b"] = self._snapshot()
            job["b"]["move"] = self._motion()
            job["press"] = None
            job["phase"], job["t"] = "after", w.time + SWEEP_AFTER
        elif job["phase"] == "after":
            c_ = self._snapshot()
            n, c = job["list"][job["i"]]
            held = self._diff(job["a"], job["b"]) + job["b"]["move"]
            stays = self._diff(job["a"], c_)          # toggles: still changed after letting go
            line = f"GP{n} {c[1]}: "
            if held:
                line += ", ".join(held)
                if stays:
                    line += "  | stays after letting go: " + ", ".join(stays)
            elif stays:
                line += "after letting go: " + ", ".join(stays)
            if c_["stored"] != job["a"]["stored"]:
                line += f" (balls in robot {job['a']['stored']}->{c_['stored']})"
            if held or stays or c_["stored"] != job["a"]["stored"]:
                job["out"].append(line)
            else:
                job["unused"].append(f"GP{n} {c[1]}")
            job["phase"], job["t"] = "settle", w.time + SWEEP_SETTLE

    def _finish_sweep(self):
        job = self.job
        lines = job["out"] or ["(no button changed any motor or servo)"]
        text = "\n".join(lines)
        unused = ", ".join(job["unused"]) or "none"
        n_unused = len(job["unused"])
        self.results = text + f"\nNo effect: {n_unused} controls. Full list saved in\nreports/ and copied to the clipboard."
        stamp = time_mod.strftime("%Y%m%d_%H%M%S")
        md = (f"# Button test: {job['name']}\n\nEach control was held {SWEEP_HOLD:g} s with the robot on blocks.\n\n"
              + "\n".join(f"- {ln}" for ln in lines) + f"\n\n**No effect:** {unused}\n")
        try:
            d = os.path.join(self.app.root_dir, "reports")
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, f"button_test_{stamp}.md")
            with open(path, "w", encoding="utf-8") as f:
                f.write(md)
            dialogs.copy_text(md)
            self.app.status(f"Button test saved to reports/{os.path.basename(path)}", seconds=9)
        except OSError as e:
            self.app.status(f"Could not save the button test: {e}", error=True)
        self.app.stop_opmode()
        self.stop_job()

    # ------------------------------------------------------------------ per frame
    def update(self, dt):
        if not self.open_:
            return
        if self.job:
            self._job_step()
        self._t -= dt
        if self._t <= 0:
            self._t = 0.1
            self.refresh()

    def refresh(self):
        d = self.dyn
        r = self.app.robot
        if "results" in d:
            d["results"].text = _fit(self.results, 50, 24 if self.tab == "buttons" else 15)
        if "motor_note" in d:
            d["motor_note"].text = ("Your OpMode is running: it controls the motors.\nSTOP it to drive them here."
                                    if self.runner_active() else "Fwd / Rev spin a motor at the power above.")
        for name, m in r.motors.items():
            e = d.get("m:" + name)
            if e:
                e.text = f"power {m.applied:+.2f}   encoder {m.position():+d}   {m.raw_tps:+.0f} ticks/s"
        for name, s in r.servos.items():
            e = d.get("s:" + name)
            if e:
                e.text = (f"power {s.power:+.2f}" if s.continuous else
                          f"position {s.commanded if s.commanded is not None else s.position:.2f}")
        if "outputs" in d:
            parts = [f"{n} {m.applied:+.2f}" for n, m in r.motors.items() if abs(m.applied) > 0.02]
            parts += [f"{n} {s.power:+.2f}" for n, s in r.servos.items() if s.continuous and abs(s.power) > 0.02]
            run = "" if self.runner_active() else "(no OpMode running: INIT + START your TeleOp)\n"
            d["outputs"].text = run + ("\n".join(_wrap(", ".join(parts), 46)) if parts else "nothing")
        if "intake" in d:
            intake = next((c for c in r.components if c["type"] == "intake"), None)
            if intake is not None:
                p = r.motor_applied(intake.get("motor", ""))
                cap = int(intake.get("capacity", 5))
                d["intake"].text = (f"Intake motor '{intake.get('motor', '')}': power {p:+.2f}\n"
                                    f"Balls in the robot: {len(r.stored)} / {cap}")
        if "cam_info" in d:
            self._refresh_camera()

    def _refresh_camera(self):
        d = self.dyn
        c = self._cam()
        if c is None:
            return
        rc = self.app.robot_cam
        pv = rc.preview.get(c["name"])
        from sim.hardware import camera_sensor
        r = self.app.robot
        bright, gx, ms, g = camera_sensor(r, c)
        by_code = c["name"] in getattr(r, "cam_exposure", {}) or c["name"] in getattr(r, "cam_gain", {})
        look = ("too DARK" if bright < 0.5 else "dark" if bright < 0.85 else "too BRIGHT"
                if bright > 1.6 else "bright" if bright > 1.15 else "normal")
        noise = ", grainy" if gx >= 3 else ""
        fps = float(c.get("fps", 0) or 0)
        d["cam_info"].text = (f"{c.get('model', 'ideal')}: FOV {c.get('fov', 70):.1f} deg, 640x480\n"
                              f"exp {ms:.0f} ms, gain {g} ({gx:.1f}x){' by code' if by_code else ' auto'}"
                              f": {look}{noise}"
                              if fps > 0 else f"ideal camera, FOV {c.get('fov', 70):.0f} deg. 640x480 picture.")
        if "focus" in d:
            f = float(c.get("focus_in", 0) or 0)
            d["focus"].text = f"{f:.0f} in" if f > 0 else "sharp"
        if pv is None:
            d["dets"].text = "(waiting for the first picture...)"
            return
        if self._tex_entity is not None and pv.get("img") is not None:
            img = tag_detect.draw(pv["img"], pv["dets"])
            self._tex.setRamImageAs(img[::-1].tobytes(), "RGB")
        if pv["dets"]:
            # what the code computes (its calibration) next to the real distance / bearing
            from sim.hardware import camera_view
            real = {t["id"]: t for t in camera_view(self.app.world, self.app.robot, c)["tags"]}
            lines = []
            for t in pv["dets"][:4]:
                s = f"tag {t['id']}: {t['range'] / 12:.2f} ft, bearing {t['bearing']:+.1f}"
                if t["id"] in real:
                    rt = real[t["id"]]
                    s += f"  (real {rt['dist'] / 12:.2f} ft, {rt['bearing']:+.1f})"
                lines.append(s)
            d["dets"].text = "Your code gets:\n" + "\n".join(lines)
        else:
            d["dets"].text = "No tags found in the picture."


def _wrap(text, n):
    out, line = [], ""
    for word in text.split(", "):
        if line and len(line) + len(word) + 2 > n:
            out.append(line + ",")
            line = word
        else:
            line = word if not line else line + ", " + word
    if line:
        out.append(line)
    return out


def _fit(text, width, max_lines):
    """Wrap each line to the panel width; keep the first max_lines lines."""
    out = []
    for ln in text.split("\n"):
        out += textwrap.wrap(ln, width, subsequent_indent="   ") or [""]
    if len(out) > max_lines:
        out = out[:max_lines - 1] + [f"... ({len(out) - max_lines + 1} more lines)"]
    return "\n".join(out)
