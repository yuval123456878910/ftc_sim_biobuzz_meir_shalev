"""3D overlays: sensor beams / camera views / AprilTags in view, the path trail, and the "ghost" robot at
the position the robot's code thinks it is at. Draws from plain data (sim.overlay_data), live or from a
replay frame."""
import math
import time as _time

from ursina import Entity, Mesh, Text, Vec3, color, destroy, scene
from ursina.models.procedural.cylinder import Cylinder
from ursina.shaders import unlit_shader

from .scene import V
from sim.overlay_data import to_field

COLS = [color.rgba(1, 0.25, 0.25, 1), color.rgba(1, 0.6, 0.6, 0.45), color.rgba(0.3, 0.9, 1, 0.8),
        color.rgba(0.3, 1, 0.4, 1), color.rgba(1, 1, 0.3, 1),
        # wheels, wheel slipping, speed, IMU, battery / current, shot path, field tiles (sim.overlay_data)
        color.rgba(0.45, 1, 0.55, 1), color.rgba(1, 0.2, 0.2, 1), color.rgba(1, 1, 1, 0.9),
        color.rgba(1, 0.55, 1, 1), color.rgba(1, 0.8, 0.35, 1), color.rgba(1, 0.65, 0.2, 1),
        color.rgba(0.85, 0.9, 1, 0.55)]
GHOST = color.rgba(1, 1, 1, 0.35)
TRAIL_Z = 0.35


def _line_entity(thickness):
    m = Mesh(vertices=[Vec3(0, 0, 0), Vec3(0, 0, 0)], colors=[color.clear, color.clear], mode="line",
             thickness=thickness)
    return Entity(model=m, shader=unlit_shader)


def _set_lines(e, verts, cols, key=None):
    """Replace the lines (skipped when nothing changed: rebuilding a mesh every frame costs frame rate)."""
    if not verts:
        if getattr(e, "_lines_key", None) == "empty":
            return
        key = "empty"
        verts, cols = [Vec3(0, 0, 0), Vec3(0, 0, 0)], [color.clear, color.clear]
    elif key is not None and getattr(e, "_lines_key", None) == key:
        return
    e._lines_key = key
    # the points are pairs (one line each), but Ursina draws one long line through all of them: make the jump from one
    # line to the next invisible
    v2, c2 = [verts[0], verts[1]], [cols[0], cols[1]]
    for i in range(2, len(verts), 2):
        a, b = verts[i], verts[i + 1]
        if a != v2[-1]:
            v2 += [v2[-1], a, a]
            c2 += [color.clear, color.clear, cols[i]]
        elif cols[i] != c2[-1]:
            v2.append(a)
            c2.append(cols[i])
        v2.append(b)
        c2.append(cols[i + 1])
    e.model.vertices = v2
    e.model.colors = c2
    e.model.generate()


def hide_from_robot_cameras(e):
    from .robot_camera import hide_from_robot_cameras as hide
    hide(e)


class Overlay:
    def __init__(self):
        self.lines = _line_entity(3)
        self.trail = _line_entity(4)
        self.labels = []
        self.ghost = Entity()
        self.ghost_box = Entity(parent=self.ghost, model="cube", color=GHOST, shader=unlit_shader)
        self.ghost_nose = Entity(parent=self.ghost, model="cube", color=color.rgba(1, 1, 1, 0.8),
                                 shader=unlit_shader)
        self.ghost_ring = Entity(parent=self.ghost, model=Cylinder(24, radius=0.5, height=1), color=GHOST,
                                 shader=unlit_shader)
        self.ghost_label = Text(parent=self.ghost, text="", scale=120, origin=(0, 0), billboard=True,
                                color=color.white)
        self.ghost.enabled = False
        for e in (self.lines, self.trail, self.ghost):
            hide_from_robot_cameras(e)
        # live trail points
        self.real_pts, self.ghost_pts = [], []

    # ------------------------------------------------------------------ sensors
    def draw_sensors(self, lines, labels):
        verts, cols = [], []
        for ax, ay, az, bx, by, bz, c in lines or []:
            verts += [V(ax, ay, az), V(bx, by, bz)]
            cols += [COLS[c], COLS[c]]
        _set_lines(self.lines, verts, cols)
        labels = labels or []
        while len(self.labels) < len(labels):
            self.labels.append(Text(parent=scene, text="", scale=100, origin=(0, 0), billboard=True))
            hide_from_robot_cameras(self.labels[-1])
        for i, t in enumerate(self.labels):
            if i < len(labels):
                x, y, z, txt, c = labels[i]
                if not t.enabled:
                    t.enabled = True
                key = (x, y, z, c)
                if getattr(t, "_ov_key", None) != key:
                    t._ov_key = key
                    t.position = V(x, y, z)
                    t.color = COLS[c]
                if t.text != txt:
                    now = _time.perf_counter()               # numbers that change every frame: 10 times a second
                    if now - getattr(t, "_ov_t", 0.0) >= 0.1 or len(t.text) == 0:
                        t._ov_t = now
                        t.text = txt
            elif t.enabled:
                t.enabled = False

    def hide_sensors(self):
        self.draw_sensors([], [])

    # ------------------------------------------------------------------ ghost
    def draw_ghost(self, robot, pose, frame, source, true_pose):
        """pose = {"x","y","h","from"} in the code's frame (inches), or None."""
        if not pose:
            self.ghost.enabled = False
            return None
        gx, gy = to_field(pose["x"], pose["y"], frame)
        self.ghost.enabled = True
        self.ghost.position = V(gx, gy, 0)
        L, W, H = 2 * robot.hl, 2 * robot.hw, max(4.0, float(getattr(robot, "height", 14)) * 0.6)
        has_h = pose.get("h") is not None
        self.ghost_box.enabled = self.ghost_nose.enabled = has_h
        self.ghost_ring.enabled = not has_h
        if has_h:
            self.ghost.rotation_y = -math.degrees(pose["h"])
            self.ghost_box.scale = Vec3(L, H, W)
            self.ghost_box.position = Vec3(0, H / 2, 0)
            self.ghost_nose.scale = Vec3(L * 0.45, 1.0, 1.6)
            self.ghost_nose.position = Vec3(L * 0.3, H + 0.6, 0)
        else:
            self.ghost.rotation_y = 0
            d = max(L, W)
            self.ghost_ring.scale = Vec3(d, 1.5, d)
            self.ghost_ring.position = Vec3(0, 0.1, 0)
        tx, ty, tth = true_pose
        off = math.hypot(gx - tx, gy - ty)
        txt = f"CODE THINKS ({source})\noff by {off / 12:.2f} ft"
        if has_h:
            dh = math.degrees((pose["h"] - tth + math.pi) % (2 * math.pi) - math.pi)
            txt += f", heading {dh:+.0f} deg"
        else:
            txt += "  (no heading in telemetry)"
        self.ghost_label.text = txt
        self.ghost_label.position = Vec3(0, H + 8, 0)
        return gx, gy

    # ------------------------------------------------------------------ trail
    def add_trail(self, real_xy, ghost_xy):
        def add(pts, p):
            if p is None:
                if pts and pts[-1] is not None:
                    pts.append(None)                   # a gap
                return
            last = next((q for q in reversed(pts) if q is not None), None) if pts else None
            if last is None or pts[-1] is None or math.hypot(p[0] - last[0], p[1] - last[1]) > 0.75:
                pts.append(p)
                if len(pts) > 6000:
                    del pts[:1000]
        add(self.real_pts, real_xy)
        add(self.ghost_pts, ghost_xy)

    def clear_trail(self):
        self.real_pts, self.ghost_pts = [], []

    def draw_trail(self, real_pts, ghost_pts, real_col):
        verts, cols = [], []
        for pts, col in ((real_pts, real_col), (ghost_pts, color.rgba(1, 1, 1, 0.85))):
            for a, b in zip(pts, pts[1:]):
                if a is None or b is None:
                    continue
                verts += [V(a[0], a[1], TRAIL_Z), V(b[0], b[1], TRAIL_Z)]
                cols += [col, col]
        key = (len(real_pts), len(ghost_pts), tuple(real_pts[-1]) if real_pts else None,
               tuple(ghost_pts[-1]) if ghost_pts and ghost_pts[-1] else None, tuple(real_col))
        _set_lines(self.trail, verts, cols, key)

    def show_grid(self, on, lines=None, labels=None):
        """Field tiles: built once (they never move), then only shown / hidden."""
        g = getattr(self, "grid", None)
        if g is None:
            if not on:
                return
            g = self.grid = _line_entity(2)
            hide_from_robot_cameras(g)
            verts, cols = [], []
            for ax, ay, az, bx, by, bz, c in lines:
                verts += [V(ax, ay, az), V(bx, by, bz)]
                cols += [COLS[c], COLS[c]]
            _set_lines(g, verts, cols, "grid")
            self.grid_labels = []
            for x, y, z, txt, c in labels:
                t = Text(parent=scene, text=txt, scale=110, origin=(0, 0), position=V(x, y, 0.3), color=COLS[c],
                         rotation_x=90)
                hide_from_robot_cameras(t)
                self.grid_labels.append(t)
        if g.enabled != on:
            g.enabled = on
            for t in self.grid_labels:
                t.enabled = on

    def hide_trail(self):
        _set_lines(self.trail, [], [])

    def destroy(self):
        for e in [self.lines, self.trail, self.ghost] + self.labels:
            destroy(e)
