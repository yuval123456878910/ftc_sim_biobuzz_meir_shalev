"""3D overlays: sensor beams / camera views / AprilTags in view, the path trail, and the "ghost" robot at
the position the robot's code thinks it is at. Draws from plain data (sim.overlay_data), live or from a
replay frame."""
import math

from ursina import Entity, Mesh, Text, Vec3, color, destroy, scene
from ursina.models.procedural.cylinder import Cylinder
from ursina.shaders import unlit_shader

from .scene import V
from sim.overlay_data import to_field

COLS = [color.rgba(1, 0.25, 0.25, 1), color.rgba(1, 0.6, 0.6, 0.45), color.rgba(0.3, 0.9, 1, 0.8),
        color.rgba(0.3, 1, 0.4, 1), color.rgba(1, 1, 0.3, 1)]
GHOST = color.rgba(1, 1, 1, 0.35)
TRAIL_Z = 0.35


def _line_entity(thickness):
    m = Mesh(vertices=[Vec3(0, 0, 0), Vec3(0, 0, 0)], colors=[color.clear, color.clear], mode="line",
             thickness=thickness)
    return Entity(model=m, shader=unlit_shader)


def _set_lines(e, verts, cols):
    if not verts:
        verts, cols = [Vec3(0, 0, 0), Vec3(0, 0, 0)], [color.clear, color.clear]
    e.model.vertices = verts
    e.model.colors = cols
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
                t.enabled = True
                t.position = V(x, y, z)
                if t.text != txt:
                    t.text = txt
                t.color = COLS[c]
            else:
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
        _set_lines(self.trail, verts, cols)

    def hide_trail(self):
        _set_lines(self.trail, [], [])

    def destroy(self):
        for e in [self.lines, self.trail, self.ghost] + self.labels:
            destroy(e)
