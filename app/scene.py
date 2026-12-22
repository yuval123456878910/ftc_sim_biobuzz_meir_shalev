"""3D view of the BIOBUZZ field (Ursina). Field coords (x, y, z) map to Ursina Vec3(x, z, y)."""
import math

import numpy as np

from ursina import Entity, Text, Vec3, color, destroy
from ursina.models.procedural.cylinder import Cylinder
from ursina.shaders import unlit_shader

from app.lit_shader import lit_shader

from sim import geometry as G
from panda3d.core import BitMask32
from sim.world import HELD, STAGED

LIT = lit_shader   # not Ursina's lit_with_shadows_shader: Mesa crashes compiling it (app/lit_shader.py)
ROBOT_CAM_MASK = BitMask32.bit(1)   # robot cameras' pictures (app/robot_camera.py)
# Ursina pushes the camera position into every entity every frame (~10k calls/s): it is set once per
# frame on the whole scene instead (SimApp.frame -> share_camera_position), which all entities inherit.
for _sh in (LIT, unlit_shader):
    _sh.default_input.pop("camera_world_position", None)
    _sh.continuous_input.pop("camera_world_position", None)


def share_camera_position():
    from ursina import camera, scene
    if not getattr(share_camera_position, "done", False):     # other Ursina modules add it back on import
        share_camera_position.done = True
        for sh in {e.shader for e in scene.entities if e.shader} | {Entity.default_shader, LIT, unlit_shader}:
            if sh is not None:
                sh.default_input.pop("camera_world_position", None)
                sh.continuous_input.pop("camera_world_position", None)
    scene.set_shader_input("camera_world_position", camera.world_position)


def skip_update_loop(root):
    """Ursina visits every entity each frame (to run its update()). Plain field / robot parts have none, so
    they are taken off that list (they are still drawn; destroy() handles entities that are not on it)."""
    from ursina import scene
    parts = {e for e in [root] + list(root.get_descendants())
             if type(e) is Entity and not hasattr(e, "update") and not hasattr(e, "input")
             and not getattr(e, "scripts", None) and e.collider is None}
    for e in parts:
        e.ignore = True
    scene.entities = [e for e in scene.entities if e not in parts]


def V(x, y, z=0.0):
    return Vec3(x, z, y)


def box(parent=None, pos=(0, 0, 0), size=(1, 1, 1), col=color.gray, shader=LIT, **kw):
    """pos/size in FIELD order (x, y, z)."""
    kwargs = dict(model="cube", position=V(*pos), scale=Vec3(size[0], size[2], size[1]), color=col, shader=shader)
    if parent is not None:
        kwargs["parent"] = parent
    kwargs.update(kw)
    return Entity(**kwargs)


_TAG_TEX = {}


def tag_texture(tag_id):
    """Texture of a real AprilTag 36h11 code (black square + white margin), or None without OpenCV."""
    if tag_id not in _TAG_TEX:
        from sim import tag_detect
        tex = None
        if tag_detect.available():
            from PIL import Image
            from ursina import Texture
            tex = Texture(Image.fromarray(tag_detect.tag_image(tag_id, 16, 1)))
        _TAG_TEX[tag_id] = tex
    return _TAG_TEX[tag_id]


def tag_entity(parent, tag_id, pos, normal, up):
    """A flat AprilTag at field point pos (in the parent's frame), its printed side facing `normal`.
    The black square is G.APRILTAG_SIZE wide; the white margin around it is one code cell."""
    tex = tag_texture(tag_id)
    size = G.APRILTAG_SIZE * 10 / 8
    kw = {"parent": parent} if parent is not None else {}
    e = Entity(model="quad", position=V(*pos), scale=size, shader=unlit_shader,
               texture=tex, color=color.white if tex else color.light_gray, **kw)
    p, n, u = V(*pos), V(*normal), V(*up)
    e.lookAt(p - n, u)              # quad's printed side faces -forward, so forward = -normal
    return e


def beam(a, b, thick=0.6, col=color.gray, parent=None):
    """A bar from field point a to field point b."""
    pa, pb = V(*a), V(*b)
    length = (pb - pa).length()
    e = Entity(model="cube", origin_z=-0.5, position=pa, scale=(thick, thick, length), color=col, shader=LIT,
               **({"parent": parent} if parent is not None else {}))
    e.look_at(pb)
    return e


def cylinder(pos, radius, height, col, parent=None, resolution=20):
    kw = {"parent": parent} if parent is not None else {}
    return Entity(model=Cylinder(resolution=resolution, radius=radius, height=height), position=V(*pos),
                  color=col, shader=LIT, **kw)


RED = color.rgb(0.85, 0.12, 0.12)
BLUE = color.rgb(0.12, 0.3, 0.9)
YELLOW = color.rgb(0.98, 0.85, 0.1)


class FieldView:
    def __init__(self, world):
        self.world = world
        self.root = Entity()
        self._build_static()
        self.hive_roots = {}
        for al, h in world.hives.items():
            self.hive_roots[al] = self._build_hive(h)
        self.ball_entities = []
        self.sync_balls(force=True)
        skip_update_loop(self.root)

    # ------------------------------------------------------------------ static field
    def _build_tile_labels(self):
        """Manual tile names (Figure 9-5): columns A-F from the red wall, rows 1-6 from the audience wall.
        Letters lie on the floor outside the audience and back walls, numbers outside the side walls."""
        out = G.FIELD_HALF + 8.0
        col = color.rgb(0.95, 0.95, 0.75)
        for i in range(6):
            c = -60 + 24 * i
            for y in (-out, out):                      # A..F along the audience wall and the back wall
                Text(parent=self.root, text="ABCDEF"[i], position=V(c, y, 0.15), rotation=(90, 0, 0),
                     origin=(0, 0), scale=340, color=col).hide(ROBOT_CAM_MASK)  # field letters are only a screen aid
            for x in (-out, out):                      # 1..6 along the red and blue walls
                Text(parent=self.root, text=str(i + 1), position=V(x, c, 0.15), rotation=(90, 0, 0),
                     origin=(0, 0), scale=340, color=col).hide(ROBOT_CAM_MASK)  # field letters are only a screen aid

    def _build_static(self):
        r = self.root
        # floor around the field
        Entity(parent=r, model="plane", scale=(420, 1, 300), position=(0, -0.62, 0), color=color.rgb(0.16, 0.17, 0.19),
               shader=LIT)
        # 36 foam tiles
        for i in range(6):
            for j in range(6):
                shade = 0.36 if (i + j) % 2 == 0 else 0.33
                box(r, (-60 + 24 * i, -60 + 24 * j, -0.3), (23.8, 23.8, 0.59), color.rgb(shade, shade, shade + 0.01))
        # perimeter walls (clear panels + aluminium rails)
        L = 2 * G.FIELD_HALF + 2 * G.WALL_THICKNESS
        o = G.FIELD_HALF + G.WALL_THICKNESS / 2
        panel = color.rgba(0.75, 0.82, 0.9, 0.28)
        rail = color.rgb(0.55, 0.57, 0.6)
        for (px, py, sx, sy) in ((o, 0, G.WALL_THICKNESS, L), (-o, 0, G.WALL_THICKNESS, L),
                                 (0, o, L, G.WALL_THICKNESS), (0, -o, L, G.WALL_THICKNESS)):
            box(r, (px, py, G.WALL_HEIGHT / 2), (sx, sy, G.WALL_HEIGHT), panel, shader=unlit_shader)
            box(r, (px, py, G.WALL_HEIGHT), (sx * 1.6 if sx < 2 else sx, sy * 1.6 if sy < 2 else sy, 1.2), rail)
            box(r, (px, py, 0.6), (sx * 1.6 if sx < 2 else sx, sy * 1.6 if sy < 2 else sy, 1.2), rail)
        self._build_tile_labels()
        # alliance areas
        for al, (x0, x1, y0, y1) in G.ALLIANCE_AREA.items():
            c = color.rgba(0.9, 0.1, 0.1, 0.35) if al == "red" else color.rgba(0.1, 0.25, 0.95, 0.35)
            box(r, ((x0 + x1) / 2, (y0 + y1) / 2, -0.55), (x1 - x0 - 4, y1 - y0, 0.1), c, shader=unlit_shader)
        # loading zones (tape outline) and gardens (filled)
        for al, (x0, x1, y0, y1) in G.LOADING_ZONE.items():
            c = RED if al == "red" else BLUE
            t = 2.0
            box(r, ((x0 + x1) / 2, y0 + t / 2, 0.03), (x1 - x0, t, 0.06), c, shader=unlit_shader)
            box(r, ((x0 + x1) / 2, y1 - t / 2, 0.03), (x1 - x0, t, 0.06), c, shader=unlit_shader)
            inner_x = x1 - t / 2 if al == "red" else x0 + t / 2
            box(r, (inner_x, (y0 + y1) / 2, 0.03), (t, y1 - y0, 0.06), c, shader=unlit_shader)
        for al, (x0, x1, y0, y1) in G.GARDEN.items():
            c = RED if al == "red" else BLUE
            box(r, ((x0 + x1) / 2, (y0 + y1) / 2, 0.03), (x1 - x0, y1 - y0, 0.06), c, shader=unlit_shader)
        # HIVE frame: two A-frames + crossbar
        frame = color.rgb(0.35, 0.36, 0.4)
        for sx in (-1, 1):
            x = sx * G.FRAME_LEG_X
            for sy in (-1, 1):
                beam((x, sy * G.FRAME_HALF_Y, 0), (x, 0, G.PIVOT_Z), 1.3, frame, r)
            beam((x, -G.FRAME_HALF_Y * 0.45, G.PIVOT_Z * 0.55), (x, G.FRAME_HALF_Y * 0.45, G.PIVOT_Z * 0.55), 0.8, frame, r)
            x0, x1, y0, y1 = G.FRAME_BARS[0 if sx < 0 else 1]      # solid bar on the floor between the two feet
            box(r, (x, 0, G.FRAME_BAR_H / 2), (x1 - x0, y1 - y0, G.FRAME_BAR_H), frame)
            # logo panel
            box(r, (x, 0, G.PIVOT_Z * 0.62), (0.3, 12, 6), color.rgb(0.95, 0.8, 0.15))
        beam((-G.FRAME_LEG_X, 0, G.PIVOT_Z), (G.FRAME_LEG_X, 0, G.PIVOT_Z), 1.5, frame, r)
        # FLOWERS
        for (fx, fy) in G.FLOWERS:
            # four green pipes around the tube
            for k in range(4):
                a = math.pi / 4 + k * math.pi / 2
                cylinder((fx + math.cos(a) * 2.2, fy + math.sin(a) * 2.2, G.FLOWER_MID_Z), 0.35,
                         G.FLOWER_TOP_Z - G.FLOWER_MID_Z, color.rgb(0.2, 0.7, 0.25), r, 8)
            cylinder((fx, fy, G.FLOWER_TOP_Z - 0.6), 2.9, 0.8, color.rgb(0.85, 0.6, 0.2), r)       # top ring
            cylinder((fx, fy, G.FLOWER_MID_Z - 0.6), 2.9, 0.8, color.rgb(0.12, 0.12, 0.12), r)     # middle ring
            cylinder((fx, fy, 0.0), 2.4, 0.43, color.rgb(0.5, 0.5, 0.5), r)                       # bottom ring
            # backstop on the wall side, square extrusion down to the floor
            wx = math.copysign(1, fx) if abs(fx) > abs(fy) else 0
            wy = math.copysign(1, fy) if abs(fy) > abs(fx) else 0
            box(r, (fx + wx * 2.6, fy + wy * 2.6, G.FLOWER_TOP_Z + 0.6), (1 if wx else 5, 1 if wy else 5, 1.3),
                color.rgb(0.45, 0.25, 0.6))
            box(r, (fx + wx * 2.3, fy + wy * 2.3, G.FLOWER_MID_Z / 2), (1, 1, G.FLOWER_MID_Z), color.rgb(0.6, 0.6, 0.6))

    def _build_hive(self, h):
        col = RED if h.alliance == "red" else BLUE
        panel = color.rgba(0.85, 0.88, 0.92, 0.35)
        pivot = Entity(parent=self.root, position=V(h.cx, 0, G.PIVOT_Z))
        # arm between the cells
        box(pivot, (0, 0, G.CELL_AXIS_UP - G.CELL_HEIGHT / 2 + 0.5), (3, 2 * G.CELL_GAP_HALF, 1.0), color.rgb(0.6, 0.6, 0.6))
        box(pivot, (0, 0, -0.5), (4, 3, 3), color.rgb(0.3, 0.3, 0.3))
        for side in (+1, -1):
            x0, x1, y0, y1, z0, z1 = h.cell_box(side)
            cy, cz = (y0 + y1) / 2, (z0 + z1) / 2
            ln = y1 - y0
            w = x1 - x0
            ht = z1 - z0
            t = 0.4
            box(pivot, (0, cy, z0), (w, ln, t), panel, shader=unlit_shader)                  # floor
            box(pivot, (x0, cy, cz), (t, ln, ht), panel, shader=unlit_shader)                # sides
            box(pivot, (x1, cy, cz), (t, ln, ht), panel, shader=unlit_shader)
            # roof (two slanted panels like the pentagon shape)
            for s in (-1, 1):
                e = box(pivot, (s * w / 4, cy, z1 - 1.6), (w / 2 + 1, ln, t), panel, shader=unlit_shader)
                e.rotation_z = s * 22
            inner = y0 if side > 0 else y1
            box(pivot, (0, inner, cz), (w, t, ht), color.rgba(0.85, 0.88, 0.92, 0.6), shader=unlit_shader)  # back wall
            # colored frame edges around the open end and the back
            for yy in (y0, y1):
                for (px, pz, sx_, sz_) in ((0, z0, w, 0.8), (0, z1, w * 0.6, 0.8), (x0, cz, 0.8, ht), (x1, cz, 0.8, ht)):
                    box(pivot, (px, yy, pz), (sx_, 0.8, sz_), col)
            # AprilTag cluster under the cell: real 36h11 codes, facing down (same spot as Hive.tag_poses)
            for tid, lx in G.hive_tags(h.alliance, side):
                tag_entity(pivot, tid, (lx, cy, z0 - G.TAG_BELOW_CELL), (0, 0, -1), (0, side, 0))
        return pivot

    # ------------------------------------------------------------------ dynamic
    def sync_balls(self, force=False):
        w = self.world
        while len(self.ball_entities) < w.n:
            self.ball_entities.append(Entity(model="sphere", shader=LIT))
        while len(self.ball_entities) > w.n:
            destroy(self.ball_entities.pop())
        # only the balls that moved, changed or appeared since the last frame are touched
        last = getattr(self, "_last_balls", None)
        cur = (w.pos.copy(), w.state.copy(), w.kind.copy(), w.radius.copy())
        if force or last is None or len(last[0]) != w.n:
            changed = range(w.n)
        else:
            diff = (np.abs(cur[0] - last[0]).max(1) > 1e-4) | (cur[1] != last[1]) | (cur[2] != last[2]) | \
                   (cur[3] != last[3])
            changed = np.nonzero(diff)[0]
        self._last_balls = cur
        for b in changed:
            e = self.ball_entities[b]
            k = int(w.kind[b])
            if force or e.scale_x != 2 * w.radius[b]:
                e.scale = 2 * w.radius[b]
                e.color = YELLOW if k == G.POLLEN else (RED if k == G.RED_NECTAR else BLUE)
            x, y, z = w.pos[b]
            e.position = V(x, y, z)
            e.visible = int(w.state[b]) != 5          # 5 = GONE (taken out of play)

    def show_frame(self, f):
        """Replay: draw a recorded frame (the live world is not touched)."""
        self._last_balls = None                       # the live view redraws every ball afterwards
        for al, ang in f.hives.items():
            self.hive_roots[al].rotation_x = -math.degrees(ang)
        n = len(f.pos)
        while len(self.ball_entities) < n:
            self.ball_entities.append(Entity(model="sphere", shader=LIT))
        for b, e in enumerate(self.ball_entities):
            if b >= n:
                e.visible = False
                continue
            k = int(f.kind[b])
            e.scale = 2 * G.KIND_RADIUS[k]
            e.color = YELLOW if k == G.POLLEN else (RED if k == G.RED_NECTAR else BLUE)
            x, y, z = f.pos[b]
            e.position = V(float(x), float(y), float(z))
            e.visible = int(f.state[b]) != 5

    def sync(self):
        for al, h in self.world.hives.items():
            self.hive_roots[al].rotation_x = -math.degrees(h.angle)
        self.sync_balls()

    def destroy(self):
        destroy(self.root)
        for e in self.ball_entities:
            destroy(e)
