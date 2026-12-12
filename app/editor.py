"""Robot editor: robot size/drive, 3D model import, and placing sensors & mechanisms on the robot."""
import copy
import math
import os

import numpy as np
from ursina import color, held_keys, window

from sim.physics import rot
from sim.robot import (COMPONENT_DEFAULTS, COMPONENT_TYPES, DEVICE_LABELS, DEVICE_TYPES, add_device,
                       code_files_using, hardware_names, load_config, missing_devices,
                       normalize_component, rename_device, rename_in_code, save_config)

from . import dialogs
from .camera_ctl import mouse_ray
from .model_loader import SUPPORTED
from .widgets import BTN, BTN_GO, BTN_ON, BTN_STOP, Cycle, Group, NumberRow, button, label, panel, text_input

NUM_PARAMS = {  # key: (caption, step, fmt)
    "fov": ("FOV (deg)", 5, "{:.0f}"), "range": ("Range (in)", 6, "{:.0f}"), "max_range": ("Max range (in)", 6, "{:.0f}"),
    "width": ("Width (in)", 0.5, "{:.1f}"), "capacity": ("Capacity (balls)", 1, "{:.0f}"),
    "max_speed": ("Exit speed (in/s)", 10, "{:.0f}"), "pitch_min": ("Hood min pitch", 5, "{:.0f}"),
    "pitch_max": ("Hood max pitch", 5, "{:.0f}"), "max_rpm": ("Max RPM", 10, "{:.0f}"),
    "ticks_per_rev": ("Ticks / rev", 1, "{:.1f}"), "feed_interval": ("Feed interval (s)", 0.05, "{:.2f}"),
    "assist_reach": ("Side wheel reach (in)", 0.5, "{:.1f}"),
}
STR_PARAMS = {"motor": "Motor name", "feeder": "Feeder servo", "hood": "Hood servo"}
TYPE_HELP = {
    "distance": "REV 2m distance: beam along the stick",
    "color": "Color sensor: sees balls/tape ~2 in away",
    "camera": "Webcam: AprilTag detections (VisionPortal)",
    "touch": "Touch sensor: pressed when touching something",
    "imu": "IMU: robot heading (yaw)",
    "odometry": "goBILDA Pinpoint: field position",
    "intake": "Intake: motor power > 0 picks balls up in front",
    "launcher": "Launcher: flywheel + feeder (servo, or CR servo windmill)",
    "motor": "Extra DcMotor (arm, lift...)",
    "servo": "Extra Servo", "crservo": "Extra continuous servo",
}


class Editor:
    def __init__(self, app):
        self.app = app
        self.group = Group()
        self.selected = None
        self.place_mode = True
        self.names_view = False        # right panel shows the hardware-name list instead of the components
        self.rows = []

    @property
    def robot(self):
        return self.app.robot

    @property
    def cfg(self):
        return self.app.robot.cfg

    # ------------------------------------------------------------------ open / close
    def open(self):
        r = self.robot
        self.app.cam.follow = None
        self.app.cam.focus(r.x, r.y, r.height / 2, 40)   # close enough that the HIVE frame stays behind the camera
        self.app.cam.pitch = 32
        # look at the robot from the field-center side (walls / flowers are behind it, not in the way)
        if math.hypot(r.x, r.y) > 1:
            self.app.cam.yaw = math.degrees(math.atan2(r.x, r.y))
        self.app.robot_views[0].set_markers_visible(True)
        self.build()

    def close(self):
        self.group.clear()
        self.app.robot_views[0].set_markers_visible(self.app.show_sensors)

    def _apply(self, rebuild_body=True):
        """Push config changes into the simulated robot and redraw it."""
        r = self.robot
        r.apply_config(self.cfg)
        view = self.app.robot_views[0]
        if rebuild_body:
            view.rebuild()
            view.set_markers_visible(True)
        else:
            view.refresh_markers()
        view.highlight(self.selected)

    # ------------------------------------------------------------------ UI
    def build(self):
        self.group.clear()
        g = self.group
        a = window.aspect_ratio
        X0 = -a / 2 + 0.01
        cfg = self.cfg
        # ---------------- left: robot
        panel(g, X0, 0.455, 0.42, 0.945)
        x, y = X0 + 0.015, 0.445
        label(g, "ROBOT", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        y -= 0.04
        label(g, "Name", x, y - 0.006, 0.7)
        text_input(g, cfg.get("name", ""), x + 0.1, y, 0.28, lambda v: cfg.__setitem__("name", v), "Robot name")
        y -= 0.045
        size = cfg["size"]
        drive = cfg["drive"]
        self.rows = []

        def num(caption, d, key, step, fmt="{:.1f}", lo=None, hi=None, rebuild=True):
            nonlocal y
            def setter(v, d=d, key=key):
                d[key] = v
                self._apply(rebuild)
            self.rows.append(NumberRow(g, caption, x, y, lambda d=d, key=key: d[key], setter, step, fmt, 0.39, lo, hi))
            y -= 0.034

        num("Length (in)", size, "length", 0.5, lo=6, hi=40)
        num("Width (in)", size, "width", 0.5, lo=6, hi=40)
        num("Height (in)", size, "height", 0.5, lo=2, hi=40)
        label(g, "Drive", x, y - 0.006, 0.7)
        Cycle(g, x + 0.17, y, 0.11, ["mecanum", "tank"], drive["type"],
              lambda v: (drive.__setitem__("type", v), self._apply()))
        y -= 0.036
        num("Max speed (in/s)", drive, "max_speed", 5, "{:.0f}", lo=5, hi=200)
        num("Track width (in)", drive, "track_width", 0.5, lo=4, hi=30)
        num("Wheel base (in)", drive, "wheel_base", 0.5, lo=4, hi=30)
        label(g, "Alliance", x, y - 0.006, 0.7)
        Cycle(g, x + 0.17, y, 0.11, ["red", "blue"], cfg.get("alliance", "red"), self._set_alliance)
        y -= 0.036
        label(g, "Drive motor names", x, y - 0.006, 0.7, color.rgb(0.7, 0.7, 0.7))
        y -= 0.03
        for i, key in enumerate(("front_left", "front_right", "back_left", "back_right")):
            xx = x + (i % 2) * 0.195
            def setm(v, key=key):
                old = drive["motors"].get(key, "")
                if old and old != v.strip():
                    self.rename_hw(old, v)
                else:
                    drive["motors"][key] = v.strip()
                    self.robot.apply_config(self.cfg)
            text_input(g, drive["motors"].get(key, ""), xx, y, 0.18, setm, f"{key} motor name")
            if i % 2 == 1:
                y -= 0.036
        y -= 0.01
        # model
        label(g, "3D MODEL", x, y, 0.85, color.rgb(1, 0.85, 0.3))
        y -= 0.034
        m = cfg["model"]
        fname = os.path.basename(m.get("file", "")) or "(none - default robot)"
        label(g, fname[:40], x, y, 0.65, color.rgb(0.7, 0.9, 1))
        y -= 0.03
        button(g, "Load model...", x, y, 0.13, on_click=self.load_model, col=BTN_ON)
        button(g, "Remove", x + 0.135, y, 0.08, on_click=self.remove_model)
        button(g, "Hitbox: " + ("on" if m.get("show_hitbox") else "off"), x + 0.22, y, 0.1,
               on_click=lambda: (m.__setitem__("show_hitbox", not m.get("show_hitbox")), self._apply(), self.build()))
        y -= 0.036
        label(g, "Units", x, y - 0.006, 0.7)
        Cycle(g, x + 0.17, y, 0.11, ["auto", "in", "mm", "cm", "m"], m.get("units", "auto"),
              lambda v: (m.__setitem__("units", v), self._apply()))
        y -= 0.036
        num("Model scale", m, "scale", 0.05, "{:.2f}", lo=0.01)
        label(g, "Rotate model", x, y - 0.006, 0.7)
        for i, ax in enumerate("XYZ"):
            button(g, f"{ax} +90", x + 0.17 + i * 0.075, y, 0.07, on_click=lambda i=i: self.rotate_model(i))
        y -= 0.036
        off = m.setdefault("offset", [0.0, 0.0, 0.0])
        for i, nm in enumerate(("Model shift fwd", "Model shift left", "Model lift")):
            num(nm, off, i, 0.25, "{:.2f}")
        info = self.app.robot_views[0].model_info if m.get("file") else None
        err = self.app.robot_views[0].model_error
        if err:
            label(g, err[:60], x, y, 0.6, color.rgb(1, 0.4, 0.4))
            y -= 0.03
        elif info:
            label(g, f"{info['triangles']} triangles, read as {info['units']}, size "
                     f"{info['size_in'][0]} x {info['size_in'][1]} x {info['size_in'][2]} in", x, y, 0.6,
                  color.rgb(0.7, 0.7, 0.7))
            y -= 0.03
        y -= 0.005
        label(g, "START POSE", x, y, 0.85, color.rgb(1, 0.85, 0.3))
        y -= 0.034
        sp = cfg.get("start_pose")
        label(g, f"({sp['x']:.1f}, {sp['y']:.1f}, {sp['heading']:.0f} deg)" if sp else "alliance default", x, y - 0.004, 0.65)
        y -= 0.03
        button(g, "Use current robot pose", x, y, 0.2, on_click=self.set_start_here)
        button(g, "Default", x + 0.205, y, 0.09, on_click=self.clear_start)

        # ---------------- right: components
        XR = a / 2 - 0.44
        panel(g, XR, 0.455, 0.43, 0.945)
        x, y = XR + 0.015, 0.445
        if self.names_view:
            self._build_names(g, x, y)
            self._build_files(g, XR)
            return
        label(g, "SENSORS & MECHANISMS", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        button(g, "Hardware names...", x + 0.27, y + 0.004, 0.13, 0.028, on_click=self.toggle_names,
               col=BTN_ON, text_size=0.6)
        y -= 0.04
        comps = cfg["components"]
        for i, c in enumerate(comps):
            xx = x + (i % 2) * 0.2
            sel = c is self.selected
            button(g, f"{c['type']}: {c['name']}"[:24], xx, y, 0.195, 0.028,
                   on_click=lambda c=c: self.select(c), col=BTN_ON if sel else BTN, text_size=0.62)
            if i % 2 == 1:
                y -= 0.031
        if len(comps) % 2 == 1:
            y -= 0.031
        y -= 0.008
        label(g, "Add:", x, y - 0.004, 0.7)
        for i, t in enumerate(COMPONENT_TYPES):
            col_i, row_i = i % 4, i // 4
            button(g, "+" + t, x + 0.05 + col_i * 0.092, y - row_i * 0.03, 0.09, 0.027,
                   on_click=lambda t=t: self.add(t), col=BTN_GO, text_size=0.6)
        y -= 0.03 * ((len(COMPONENT_TYPES) + 3) // 4) + 0.01
        c = self.selected
        if c is None:
            label(g, "Select a component to edit it.\nThen LEFT-CLICK on the robot to place it there.\n"
                     "Arrow keys / PageUp / PageDown nudge it,\n[ and ] turn it. Hold SHIFT for bigger steps.",
                  x, y, 0.65, color.rgb(0.75, 0.75, 0.75))
        else:
            label(g, TYPE_HELP.get(c["type"], ""), x, y, 0.62, color.rgb(0.7, 0.9, 1))
            y -= 0.03
            label(g, "Name", x, y - 0.006, 0.7)
            text_input(g, c["name"], x + 0.1, y, 0.29, lambda v, c=c: self.rename(c, v), "Device name (used in hardwareMap)")
            y -= 0.04
            pos = c["pos"]
            for i, nm in enumerate(("X  forward (in)", "Y  left (in)", "Z  up (in)")):
                self.rows.append(NumberRow(g, nm, x, y, lambda i=i: pos[i],
                                           lambda v, i=i: (pos.__setitem__(i, v), self._apply(False)), 0.25, "{:.2f}", 0.4))
                y -= 0.034
            for key, cap in (("yaw", "Yaw (deg, left +)"), ("pitch", "Pitch (deg, up +)")):
                c.setdefault(key, 0.0)
                self.rows.append(NumberRow(g, cap, x, y, lambda key=key: c[key],
                                           lambda v, key=key: (c.__setitem__(key, v), self._apply(False)), 5, "{:.0f}", 0.4))
                y -= 0.034
            for key, (cap, step, fmt) in NUM_PARAMS.items():
                if key in COMPONENT_DEFAULTS.get(c["type"], {}):
                    self.rows.append(NumberRow(g, cap, x, y, lambda key=key: c[key],
                                               lambda v, key=key: (c.__setitem__(key, v), self._apply(True)), step, fmt, 0.4))
                    y -= 0.034
            for key, cap in STR_PARAMS.items():
                if key in COMPONENT_DEFAULTS.get(c["type"], {}):
                    label(g, cap, x, y - 0.006, 0.7)
                    text_input(g, c.get(key, ""), x + 0.15, y, 0.24,
                               lambda v, key=key, c=c: (c.__setitem__(key, v.strip()), self.robot.apply_config(self.cfg)), cap)
                    y -= 0.038
            y -= 0.005
            button(g, "Click-to-place: " + ("ON" if self.place_mode else "off"), x, y, 0.17,
                   on_click=self.toggle_place, col=BTN_ON if self.place_mode else BTN)
            button(g, "Duplicate", x + 0.175, y, 0.1, on_click=self.duplicate)
            button(g, "Delete", x + 0.28, y, 0.1, on_click=self.delete, col=BTN_STOP)

        self._build_files(g, XR)

    def _build_files(self, g, XR):
        y = -0.445
        button(g, "Save", XR + 0.015, y, 0.09, on_click=self.save, col=BTN_GO)
        button(g, "Save as...", XR + 0.11, y, 0.1, on_click=self.save_as)
        button(g, "Open...", XR + 0.215, y, 0.09, on_click=self.open_config)
        button(g, "Done", XR + 0.31, y, 0.09, on_click=lambda: self.app.set_mode("sandbox"), col=BTN_ON)
        label(g, f"File: {os.path.basename(self.app.config_path)}", XR + 0.015, y + 0.03, 0.6, color.rgb(0.7, 0.7, 0.7))

    def _build_names(self, g, x, y):
        """HARDWARE CONFIG: every device name the OpModes use, each with a Rename button."""
        label(g, "HARDWARE NAMES", x, y, 1.0, color.rgb(1, 0.85, 0.3))
        button(g, "Back", x + 0.31, y + 0.004, 0.09, 0.028, on_click=self.toggle_names, col=BTN_ON, text_size=0.62)
        y -= 0.036
        label(g, "The names your code passes to hardwareMap.get(...).\n"
                 "Rename updates the whole robot config, then\noffers to update your OpMode files too.",
              x, y, 0.6, color.rgb(0.7, 0.9, 1))
        y -= 0.07
        label(g, "ADD A DEVICE", x, y, 0.75, color.rgb(1, 0.85, 0.3))
        y -= 0.028
        for i, t in enumerate(DEVICE_TYPES):
            col_i, row_i = i % 5, i // 5
            button(g, "+" + DEVICE_LABELS[t], x + col_i * 0.08, y - row_i * 0.03,
                   0.077, 0.027, on_click=lambda t=t: self.ask_add_device(t), col=BTN_GO, text_size=0.58)
        y -= 0.064
        button(g, "Add missing devices from my code", x, y, 0.3, 0.028, on_click=self.add_missing, col=BTN_ON,
               text_size=0.6)
        y -= 0.04
        names = hardware_names(self.cfg)
        row_h = 0.032 if len(names) <= 12 else (0.027 if len(names) <= 15 else 0.022)
        for name, what in names:
            if y < -0.39:
                label(g, f"... and {len(names) - names.index((name, what))} more", x, y, 0.6)
                break
            button(g, name[:22], x, y, 0.15, row_h - 0.004, col=color.rgb(0.1, 0.11, 0.14), text_size=0.64,
                   on_click=lambda n=name: self.ask_rename(n))
            desc = ", ".join(what)
            label(g, desc if len(desc) <= 30 else desc[:29] + "...", x + 0.155, y - 0.006, 0.55,
                  color.rgb(0.75, 0.75, 0.75))
            button(g, "Rename", x + 0.335, y, 0.065, row_h - 0.004, text_size=0.6,
                   on_click=lambda n=name: self.ask_rename(n))
            y -= row_h

    def ask_add_device(self, t):
        base = {"motor": "motor", "servo": "servo", "crservo": "crservo", "distance": "distance",
                "color": "color", "touch": "touch", "imu": "imu", "camera": "Webcam", "odometry": "pinpoint"}[t]
        n, k = base, 1
        while any(nm == n for nm, _ in hardware_names(self.cfg)) or any(c["name"] == n for c in self.cfg["components"]):
            k += 1
            n = f"{base}{k}"
        v = dialogs.ask_string(f"New {DEVICE_LABELS[t]} - name it like in your code", n)
        if v is None:
            return
        try:
            c = add_device(self.cfg, t, v)
        except ValueError as e:
            self.app.status(str(e), error=True)
            return
        self.selected = c
        self._apply(True)
        self.build()
        self.app.status(f'Added {DEVICE_LABELS[t]} "{c["name"]}". Use Back, then left-click the robot to place it. '
                        f'Press Save to keep it.')

    def add_missing(self):
        """Scan the OpModes for hardwareMap.get(...) names the robot doesn't have and add them."""
        miss = missing_devices(self.cfg, self.app.opmode_dir)
        if not miss:
            self.app.status("Every device your OpModes ask for is already in the robot config.")
            return
        items = [f"{n}   -   {DEVICE_LABELS[t]}, used in {os.path.basename(fs[0])}"
                 f"{f' and {len(fs) - 1} more' if len(fs) > 1 else ''}" for n, t, fs in miss]
        # tick the ones used by the OpModes picked in the Sandbox / Match lists (or all, if none is picked)
        picked = set()
        for cyc, lst in ((self.app.auto_cycle, self.app.autos), (self.app.tele_cycle, self.app.teleops)):
            for cls in lst:
                if cls._opmode_name == cyc.value and getattr(cls, "_opmode_file", None):
                    picked.add(os.path.basename(cls._opmode_file))
        checked = [not picked or any(os.path.basename(f) in picked for f in fs) for _, _, fs in miss]
        note = ""
        if any(t == "motor" for _, t, _ in miss):
            note = ("New motors are extra motors. If one is really a drive motor, don't tick it: rename the "
                    "drive motor to that name instead (Rename, next to the drive motor).")
        sel = dialogs.pick_many("Add missing devices",
                                f"Your OpModes ask hardwareMap for {len(miss)} name{'s' if len(miss) != 1 else ''} "
                                f"this robot doesn't have.\nTick the ones to add:", items, checked, note)
        if not sel:
            return
        added = 0
        for k in sel:
            n, t, _ = miss[k]
            try:
                add_device(self.cfg, t, n)
                added += 1
            except ValueError:
                pass
        self._apply(True)
        self.build()
        self.app.status(f"Added {added} device{'s' if added != 1 else ''}. Place them on the robot, then press Save.")

    def toggle_names(self):
        self.names_view = not self.names_view
        self.build()

    def ask_rename(self, old):
        v = dialogs.ask_string(f'Rename "{old}" to', old)
        if v is not None:
            self.rename_hw(old, v)

    def rename_hw(self, old, new):
        """Rename a device in the config (and everything that points at it), then offer to fix the code."""
        new = (new or "").strip()
        try:
            n = rename_device(self.cfg, old, new)
        except ValueError as e:
            self.app.status(str(e), error=True)
            self.build()
            return False
        if n == 0:
            self.build()
            return True
        self._apply(True)
        msg = f'Renamed "{old}" to "{new}" ({n} place{"s" if n != 1 else ""} in the robot config).'
        files = code_files_using(self.app.opmode_dir, old)
        if files:
            rel = [os.path.relpath(f, self.app.opmode_dir) for f in files]
            shown = "\n".join("  " + r for r in rel[:12]) + ("\n  ..." if len(rel) > 12 else "")
            if dialogs.ask_yes_no("Update your code too?",
                                  f'These OpMode files use "{old}":\n{shown}\n\n'
                                  f'Replace "{old}" with "{new}" in them?'):
                k = rename_in_code(files, old, new)
                self.app.load_opmodes()
                msg += f" Updated {k} OpMode file{'s' if k != 1 else ''}."
            else:
                msg += f' {len(files)} OpMode file{"s" if len(files) != 1 else ""} still use "{old}".'
        msg += " Press Save to keep it."
        self.build()
        self.app.status(msg)
        return True

    # ------------------------------------------------------------------ actions
    def select(self, c):
        self.selected = c
        self.app.robot_views[0].highlight(c)
        self.build()

    def add(self, t):
        names = {c["name"] for c in self.cfg["components"]}
        base = {"distance": "distance", "color": "color", "camera": "Webcam", "touch": "touch", "imu": "imu",
                "odometry": "pinpoint", "intake": "intake", "launcher": "launcher", "motor": "motor",
                "servo": "servo", "crservo": "crservo"}[t]
        n, k = base, 1
        while n in names:
            k += 1
            n = f"{base}{k}"
        r = self.robot
        c = normalize_component({"type": t, "name": n, "pos": [round(r.hl, 2), 0.0, 3.0], "yaw": 0.0})
        if t == "intake":
            c["motor"] = "intake" if "intake" not in names else n
        if t == "launcher":
            for key in ("motor", "feeder", "hood"):
                c[key] = f"{n}_{key}"
        self.cfg["components"].append(c)
        self.selected = c
        self._apply(True)
        self.build()

    def rename(self, c, v):
        v = v.strip()
        if not v or v == c["name"]:
            return
        if c["type"] in ("intake", "launcher"):          # a mechanism's own name isn't a hardwareMap device
            if any(o is not c and o.get("name") == v for o in self.cfg["components"]):
                self.app.status(f'"{v}" is already used.', error=True)
                self.build()
                return
            c["name"] = v
            self.robot.apply_config(self.cfg)
            self.build()
        else:
            self.rename_hw(c["name"], v)

    def delete(self):
        if self.selected in self.cfg["components"]:
            self.cfg["components"].remove(self.selected)
        self.selected = None
        self._apply(True)
        self.build()

    def duplicate(self):
        if not self.selected:
            return
        c = copy.deepcopy(self.selected)
        c["name"] = c["name"] + "_copy"
        c["pos"][1] = -c["pos"][1] if abs(c["pos"][1]) > 0.1 else c["pos"][1] + 2
        if "yaw" in c and abs(c["yaw"]) not in (0, 180):
            c["yaw"] = -c["yaw"]
        self.cfg["components"].append(c)
        self.selected = c
        self._apply(True)
        self.build()

    def toggle_place(self):
        self.place_mode = not self.place_mode
        self.build()

    def _set_alliance(self, v):
        self.cfg["alliance"] = v
        self.robot.alliance = v
        self._apply()

    def set_start_here(self):
        r = self.robot
        self.cfg["start_pose"] = {"x": round(r.x, 2), "y": round(r.y, 2), "heading": round(math.degrees(r.th), 1)}
        self.build()

    def clear_start(self):
        self.cfg["start_pose"] = None
        self.build()

    def rotate_model(self, axis):
        rotn = self.cfg["model"].setdefault("rotation", [0.0, 0.0, 0.0])
        rotn[axis] = (rotn[axis] + 90) % 360
        self._apply()

    def load_model(self):
        path = dialogs.open_file("Choose your robot 3D model",
                                 [("3D models", " ".join("*" + e for e in SUPPORTED)), ("All files", "*.*")])
        if not path:
            return
        m = self.cfg["model"]
        m["file"] = path
        m["units"] = "auto"
        m["scale"] = 1.0
        m["rotation"] = [0.0, 0.0, 0.0]
        m["offset"] = [0.0, 0.0, 0.0]
        self.app.status("Loading model... (big files can take a few seconds)")
        self._apply()
        view = self.app.robot_views[0]
        if view.model_error:
            self.app.status(view.model_error, error=True)
        else:
            info = view.model_info
            self.app.status(f"Model loaded: {info['triangles']} triangles. Size {info['size_in']} in. "
                            "If it looks sideways use the Rotate buttons.")
        self.build()

    def remove_model(self):
        self.cfg["model"]["file"] = ""
        self._apply()
        self.build()

    def save(self):
        save_config(self.cfg, self.app.config_path)
        self.app.status(f"Saved {self.app.config_path}")

    def save_as(self):
        path = dialogs.save_file("Save robot config", self.app.config_path)
        if path:
            self.app.config_path = path
            self.save()
            self.build()

    def open_config(self):
        path = dialogs.open_file("Open robot config", [("Robot config", "*.json")],
                                 initialdir=os.path.dirname(self.app.config_path))
        if path:
            self.app.load_robot_config(path)
            self.selected = None
            self.build()

    # ------------------------------------------------------------------ input
    def input(self, key):
        c = self.selected
        if c is None or self._typing():
            return
        k = 1.0 if held_keys["shift"] else 0.25
        moves = {"up arrow": (0, k), "down arrow": (0, -k), "left arrow": (1, k), "right arrow": (1, -k),
                 "page up": (2, k), "page down": (2, -k)}
        if key in moves or key.replace(" hold", "") in moves:
            i, dv = moves[key.replace(" hold", "")]
            c["pos"][i] = round(c["pos"][i] + dv, 3)
            self._apply(False)
            self._refresh_rows()
        elif key in ("[", "]"):
            c["yaw"] = (c.get("yaw", 0) + (15 if held_keys["shift"] else 5) * (1 if key == "[" else -1) + 180) % 360 - 180
            self._apply(False)
            self._refresh_rows()
        elif key == "delete":
            self.delete()

    def _refresh_rows(self):
        for r in self.rows:
            r.refresh()

    def _typing(self):
        return False

    def click(self):
        """Left click in the 3D view: place the selected component where the ray hits the robot."""
        if not (self.place_mode and self.selected):
            return
        ray = mouse_ray()
        if ray is None:
            return
        hit = self.pick_robot(*ray)
        if hit is None:
            self.app.status("Click ON the robot to place the component there")
            return
        p, n = hit
        c = self.selected
        c["pos"] = [round(p[0], 2), round(p[1], 2), round(p[2], 2)]
        # point the component away from the surface it was put on (horizontal faces keep the yaw)
        if abs(n[2]) < 0.7 and c["type"] not in ("imu", "odometry", "motor", "servo", "crservo"):
            c["yaw"] = round(math.degrees(math.atan2(n[1], n[0])) / 5) * 5
        elif n[2] <= -0.7 and c["type"] == "color":
            c["pitch"] = -90.0
        self._apply(False)
        self.build()

    def pick_robot(self, o, d):
        """Ray (field coords) vs. the robot (model triangles or its box). Returns (point, normal) in robot frame."""
        r = self.robot
        ox, oy = rot(o[0] - r.x, o[1] - r.y, -r.th)
        dx, dy = rot(d[0], d[1], -r.th)
        O = np.array([ox, oy, o[2]])
        D = np.array([dx, dy, d[2]])
        tris = self.app.robot_views[0].model_tris
        if tris is not None:
            return _ray_triangles(O, D, tris)
        # box from (-hl,-hw,0) to (hl,hw,h)
        lo = np.array([-r.hl, -r.hw, 0.0])
        hi = np.array([r.hl, r.hw, r.height])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (lo - O) / D, (hi - O) / D
        tmin = np.nanmax(np.minimum(t1, t2))
        tmax = np.nanmin(np.maximum(t1, t2))
        if tmax < max(tmin, 0):
            return None
        P = O + D * tmin
        n = np.zeros(3)
        axis = int(np.argmax(np.minimum(np.abs(P - lo), np.abs(P - hi)) * -1))
        n[axis] = 1.0 if abs(P[axis] - hi[axis]) < abs(P[axis] - lo[axis]) else -1.0
        return P, n


def _ray_triangles(O, D, tris):
    """Moller-Trumbore on all triangles at once. tris: (F,3,3)."""
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    h = np.cross(D, e2)
    a = (e1 * h).sum(1)
    ok = np.abs(a) > 1e-9
    f = np.zeros_like(a)
    f[ok] = 1.0 / a[ok]
    s = O - v0
    u = f * (s * h).sum(1)
    q = np.cross(s, e1)
    v = f * (q @ D)
    t = f * (q * e2).sum(1)
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
    if not hit.any():
        return None
    i = np.where(hit)[0][np.argmin(t[hit])]
    n = np.cross(e1[i], e2[i])
    n /= np.linalg.norm(n) + 1e-12
    if np.dot(n, D) > 0:
        n = -n
    return O + D * t[i], n
