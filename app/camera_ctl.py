"""Orbit camera (right-drag rotate, middle-drag / shift+right-drag pan, wheel zoom) and mouse picking."""
import builtins
import math

from panda3d.core import Point2, Point3
from ursina import Vec3, camera, held_keys, mouse, time

PRESETS = {
    "audience": (0.0, 4.0, 10.0, 0.0, 48.0, 255.0),     # target x, y(field), z, yaw, pitch, distance
    "top": (0.0, 0.0, 0.0, 0.0, 89.0, 260.0),
    "red": (0.0, 0.0, 10.0, 90.0, 32.0, 210.0),       # behind the red alliance area, looking toward blue
    "blue": (0.0, 0.0, 10.0, -90.0, 32.0, 210.0),
}


class OrbitCamera:
    def __init__(self):
        camera.fov = 50
        camera.clip_plane_far = 3000
        self.tx, self.ty, self.tz = 0.0, 0.0, 10.0
        self.yaw, self.pitch, self.dist = 0.0, 42.0, 230.0
        self.follow = None          # robot to follow
        self.enabled_input = True
        self.preset("audience")

    def preset(self, name):
        self.follow = None
        self.tx, self.ty, self.tz, self.yaw, self.pitch, self.dist = PRESETS[name]

    def focus(self, x, y, z, dist=None):
        self.tx, self.ty, self.tz = x, y, z
        if dist:
            self.dist = dist

    def zoom(self, direction):
        self.dist *= 0.88 if direction > 0 else 1 / 0.88
        self.dist = max(8.0, min(700.0, self.dist))

    def update(self, over_ui):
        if self.enabled_input and not over_ui or mouse.right or mouse.middle:
            if mouse.right and not held_keys["shift"]:
                self.yaw -= mouse.velocity[0] * 220
                self.pitch -= mouse.velocity[1] * 160
                self.pitch = max(5.0, min(89.5, self.pitch))
            elif mouse.middle or (mouse.right and held_keys["shift"]):
                k = self.dist * 1.1
                dx, dy = -mouse.velocity[0] * k, -mouse.velocity[1] * k
                cy, sy = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
                # screen right = (cos yaw, -sin yaw) in field xy ; screen up = (sin yaw, cos yaw)
                self.tx += dx * cy + dy * sy
                self.ty += -dx * sy + dy * cy
        if self.follow is not None:
            r = self.follow
            self.tx += (r.x - self.tx) * min(1, time.dt * 6)
            self.ty += (r.y - self.ty) * min(1, time.dt * 6)
            self.tz = 8
        # camera sits "behind" the target: yaw 0 = looking from the audience (-y) toward +y
        p = math.radians(self.pitch)
        yw = math.radians(self.yaw)
        cx = self.tx - math.sin(yw) * math.cos(p) * self.dist
        cy = self.ty - math.cos(yw) * math.cos(p) * self.dist
        cz = self.tz + math.sin(p) * self.dist
        camera.position = Vec3(cx, cz, cy)
        camera.lookAt(Vec3(self.tx, self.tz, self.ty), Vec3(0, 1, 0))   # keep the horizon level


def mouse_ray():
    """World ray under the mouse, in FIELD coordinates: (origin, direction) or None."""
    base = builtins.base
    if not base.mouseWatcherNode.hasMouse():
        return None
    m = base.mouseWatcherNode.getMouse()
    near, far = Point3(), Point3()
    if not base.camLens.extrude(Point2(m.x, m.y), near, far):
        return None
    render = builtins.render
    n = render.getRelativePoint(base.cam, near)
    f = render.getRelativePoint(base.cam, far)
    o = (n.x, n.z, n.y)
    d = (f.x - n.x, f.z - n.z, f.y - n.y)
    L = math.sqrt(sum(v * v for v in d))
    return o, tuple(v / L for v in d)


def ground_point(h=0.0):
    r = mouse_ray()
    if r is None:
        return None
    o, d = r
    if abs(d[2]) < 1e-6:
        return None
    t = (h - o[2]) / d[2]
    if t < 0:
        return None
    return o[0] + d[0] * t, o[1] + d[1] * t
