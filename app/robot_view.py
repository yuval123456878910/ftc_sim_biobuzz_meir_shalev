"""3D view of one robot: default chassis or the team's CAD model, plus sensor/mechanism markers."""
import math
import traceback

from ursina import Entity, Text, Vec3, color, destroy
from ursina.models.procedural.cone import Cone
from ursina.models.procedural.cylinder import Cylinder
from ursina.shaders import unlit_shader
from .lit_shader import lit_shader

from .model_loader import build_robot_model
from .scene import BLUE, RED, ROBOT_CAM_MASK, V, skip_update_loop
from sim import geometry as G

LIT = lit_shader   # not Ursina's lit_with_shadows_shader: Mesa crashes compiling it (app/lit_shader.py)

MARKER_COLORS = {
    "distance": color.rgb(1.0, 0.3, 0.3), "color": color.rgb(1.0, 0.55, 0.1), "camera": color.rgb(0.2, 0.9, 1.0),
    "touch": color.rgb(0.9, 0.9, 0.2), "imu": color.rgb(0.7, 0.4, 1.0), "odometry": color.rgb(0.4, 1.0, 0.5),
    "intake": color.rgb(0.2, 1.0, 0.2), "launcher": color.rgb(1.0, 0.2, 0.9), "motor": color.rgb(0.8, 0.8, 0.8),
    "servo": color.rgb(0.6, 0.8, 1.0), "crservo": color.rgb(0.6, 0.8, 1.0),
}


def L(x, y, z=0.0):
    """Robot-frame (x fwd, y left, z up) -> Ursina local of the robot root."""
    return Vec3(x, z, y)


class RobotView:
    def __init__(self, robot):
        self.robot = robot
        self.root = Entity()
        self.body = None
        self.model_entity = None
        self.hitbox = None
        self.markers = []
        self.beams = {}
        self.model_info = None
        self.model_error = None
        self.model_tris = None          # (F,3,3) triangles in robot frame, for click-to-place
        self.show_markers = False
        self.selected = None
        self.rebuild()

    # ------------------------------------------------------------------ build
    def rebuild(self):
        for e in list(self.root.children):
            destroy(e)
        self.markers = []
        self.beams = {}
        r = self.robot
        cfg = r.cfg
        self.model_entity = None
        self.model_error = None
        self.model_tris = None
        mcfg = cfg.get("model", {})
        if mcfg.get("file"):
            try:
                node, info = build_robot_model(mcfg)
                self.model_entity = Entity(parent=self.root, model=node, shader=LIT)
                self.model_tris = info.pop("tris")
                self.model_info = info
            except Exception as ex:
                self.model_error = f"Could not load model: {ex}"
                traceback.print_exc()
        if self.model_entity is None:
            self._default_body()
        col = RED if r.alliance == "red" else BLUE
        # alliance colored bumper ring + direction arrow (always visible so you know the front)
        t = 0.8
        for (px, py, sx, sy) in ((r.hl - t / 2, 0, t, 2 * r.hw), (-r.hl + t / 2, 0, t, 2 * r.hw),
                                 (0, r.hw - t / 2, 2 * r.hl, t), (0, -r.hw + t / 2, 2 * r.hl, t)):
            Entity(parent=self.root, model="cube", position=L(px, py, 2.2), scale=Vec3(sx, 1.6, sy), color=col, shader=LIT)
        # cone points +y by default; rotation_z=90 turns it to +x = robot forward
        Entity(parent=self.root, model=Cone(4, radius=1.4, height=3.5), rotation=(0, 0, 90),
               position=L(r.hl - 5, 0, r.height + 0.5), color=color.yellow, shader=unlit_shader)
        # screen aids (hitbox, name label, sensor markers) live under one node the robot's camera never draws
        self.aids = Entity(parent=self.root)
        self.aids.hide(ROBOT_CAM_MASK)
        self.hitbox = Entity(parent=self.aids, model="wireframe_cube", position=L(0, 0, r.height / 2),
                             scale=Vec3(2 * r.hl, r.height, 2 * r.hw), color=color.rgba(1, 1, 0.3, 0.8),
                             shader=unlit_shader)
        self.hitbox.visible = bool(mcfg.get("show_hitbox")) or (self.model_entity is not None and self.show_markers)
        self.label = Text(parent=self.aids, text="", position=L(0, 0, r.height + 4), scale=40, origin=(0, 0),
                          billboard=True, color=color.white)
        self._build_markers()
        skip_update_loop(self.root)
        self.sync()

    def _default_body(self):
        r = self.robot
        dark = color.rgb(0.22, 0.23, 0.26)
        metal = color.rgb(0.6, 0.62, 0.66)
        # chassis plate, side rails, top deck
        Entity(parent=self.root, model="cube", position=L(0, 0, 2.2), scale=Vec3(2 * r.hl - 1.6, 1.2, 2 * r.hw - 4),
               color=dark, shader=LIT)
        for s in (-1, 1):
            Entity(parent=self.root, model="cube", position=L(0, s * (r.hw - 2.5), 4.5),
                   scale=Vec3(2 * r.hl - 2, 6, 1.0), color=metal, shader=LIT)
        Entity(parent=self.root, model="cube", position=L(-1, 0, r.height - 0.6), scale=Vec3(2 * r.hl - 6, 0.5, 2 * r.hw - 6),
               color=color.rgb(0.3, 0.32, 0.36), shader=LIT)
        for sx in (-1, 1):            # 4 posts holding the deck
            for sy in (-1, 1):
                Entity(parent=self.root, model="cube", position=L(sx * (r.hl - 4), sy * (r.hw - 3.5), r.height / 2),
                       scale=Vec3(1, r.height - 1, 1), color=metal, shader=LIT)
        # wheels (mecanum look: dark cylinders with roller bands)
        for sx in (-1, 1):
            for sy in (-1, 1):
                wcx, wcy = sx * (r.wheelbase / 2), sy * (r.hw - 1.6)
                Entity(parent=self.root, model=Cylinder(16, radius=2.05, height=1.5, direction=(0, 0, 1)),
                       position=L(wcx, wcy - 0.75, 2.05), color=color.rgb(0.1, 0.1, 0.1), shader=LIT)
        # mechanisms
        for c in r.components:
            px, py, pz = c["pos"]
            if c["type"] == "intake":
                w = float(c.get("width", 12))
                Entity(parent=self.root, model=Cylinder(12, radius=1.1, height=w, direction=(0, 0, 1)),
                       position=L(px, py - w / 2, max(1.2, pz)), color=color.rgb(0.15, 0.6, 0.2), shader=LIT)
            elif c["type"] == "launcher":
                e = Entity(parent=self.root, model="cube", origin_z=-0.5, position=L(px, py, pz),
                           scale=Vec3(4, 4, 7), color=color.rgb(0.55, 0.15, 0.5), shader=LIT)
                e.rotation = Vec3(-float(c.get("pitch", 45)), 90 - float(c.get("yaw", 0)), 0)
        self._storage_tray()

    def _storage_tray(self):
        """A ramp under the stored balls (from the intake to the launcher), so held balls sit on something."""
        from sim.world import World
        r = self.robot
        comps = r.cfg.get("components", [])
        la = next((c for c in comps if c.get("type") == "launcher"), None)
        it = next((c for c in comps if c.get("type") == "intake"), None)
        if la is None or it is None:
            return
        rb = G.POLLEN_R
        (ax, ay, az), (bx, by, bz) = la["pos"], it["pos"]
        length = math.hypot(bx - ax, by - ay)
        if length < 1:
            return
        z_lo, z_hi = World.storage_ramp_z(r, rb, az, bz)
        lim = r.hl - 0.5
        x0, y0 = max(-lim, min(lim, ax)), ay                         # launcher end (high)
        x1, y1 = max(-lim, min(lim, bx)), by                         # intake end (low)
        run = math.hypot(x1 - x0, y1 - y0)
        if run < 1:
            return
        pitch = math.degrees(math.atan2(z_hi - z_lo, run))           # rises toward the launcher
        yaw = math.degrees(math.atan2(y0 - y1, x0 - x1))
        width = min(2 * r.hw - 3, 4 * rb + 1.5)
        e = Entity(parent=self.root, model="cube", origin_z=-0.5, position=L(x1, y1, z_lo - rb - 0.25),
                   scale=Vec3(width, 0.4, math.hypot(run, z_hi - z_lo)), color=color.rgb(0.35, 0.37, 0.42),
                   shader=LIT)
        e.rotation = Vec3(-pitch, 90 - yaw, 0)

    def _build_markers(self):
        r = self.robot
        for c in r.components:
            col = MARKER_COLORS.get(c["type"], color.white)
            px, py, pz = c["pos"]
            m = Entity(parent=self.aids, position=L(px, py, pz))
            Entity(parent=m, model="sphere", scale=1.1, color=col, shader=unlit_shader)
            # direction stick
            stick = Entity(parent=m, model="cube", origin_z=-0.5, scale=(0.25, 0.25, 4), color=col, shader=unlit_shader)
            if c["type"] == "camera":
                Entity(parent=m, model=Cone(8, radius=1.6, height=3), rotation=(90, 0, 0), color=col,
                       shader=unlit_shader)
            m.comp = c
            m.stick = stick
            m.visible = self.show_markers
            self._orient_marker(m)
            self.markers.append(m)

    def _orient_marker(self, m):
        c = m.comp
        yaw = math.radians(c.get("yaw", 0))
        pitch = math.radians(c.get("pitch", 0))
        # Ursina: rotation_y = -yaw (CCW), rotation_x = -pitch (nose up)
        m.rotation = Vec3(-math.degrees(pitch), -math.degrees(yaw) + 90, 0)

    # ------------------------------------------------------------------ per frame
    def set_markers_visible(self, v):
        self.show_markers = v
        for m in self.markers:
            m.visible = v
        if self.hitbox:
            self.hitbox.visible = v or bool(self.robot.cfg.get("model", {}).get("show_hitbox"))

    def refresh_markers(self):
        for m in self.markers:
            destroy(m)
        self.markers = []
        self._build_markers()
        self.set_markers_visible(self.show_markers)
        self.highlight(self.selected)

    def highlight(self, comp):
        self.selected = comp
        for m in self.markers:
            sel = m.comp is comp
            m.scale = 1.8 if sel else 1.0
            px, py, pz = m.comp["pos"]
            m.position = L(px, py, pz)
            self._orient_marker(m)

    def sync(self, label=""):
        r = self.robot
        self.root.position = V(r.x, r.y, 0)
        self.root.rotation_y = -math.degrees(r.th)
        if self.label.text != label:
            self.label.text = label

    def show_pose(self, x, y, th, visible=True):
        """Replay: put the model at a recorded pose."""
        self.root.position = V(x, y, 0)
        self.root.rotation_y = -math.degrees(th)
        self.root.enabled = visible

    def sensor_beams(self, world, on):
        """Draw distance sensor beams to what they hit."""
        r = self.robot
        for c in r.components:
            if c["type"] != "distance":
                continue
            e = self.beams.get(c["name"])
            if not on:
                if e:
                    e.visible = False
                continue
            if e is None:
                e = Entity(model="cube", origin_z=-0.5, color=color.rgba(1, 0.2, 0.2, 0.7), shader=unlit_shader)
                self.beams[c["name"]] = e
            p, d = r.comp_world(c)
            # what the sensor reads (the code's last reading, else a new one); red = got a reading, gray = none
            st = getattr(r, "tof_state", {}).get(c["name"])
            if st is not None and abs(world.time - st["t"]) < 0.2:
                dist = st["v"]
            else:
                from sim.hardware import tof_measure
                dist = tof_measure(world, r, c)
            e.color = color.rgba(1, 0.2, 0.2, 0.7) if dist is not None else color.rgba(0.6, 0.6, 0.6, 0.5)
            dist = dist if dist is not None else float(c.get("max_range", 78))
            a = V(*p)
            b = V(p[0] + d[0] * dist, p[1] + d[1] * dist, p[2] + d[2] * dist)
            e.visible = True
            e.position = a
            e.scale = (0.25, 0.25, max(0.01, dist))
            e.look_at(b)

    def destroy(self):
        for e in self.beams.values():
            destroy(e)
        destroy(self.root)
