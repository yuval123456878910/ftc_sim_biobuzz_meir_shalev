"""The simulated BIOBUZZ field: scoring elements, HIVES, FLOWERS, robots and their interaction."""
import math
import random

import numpy as np

from . import geometry as G
from .hardware import camera_tick
from .physics import (obb_circle_push, obb_corners, quad_overlaps_rect, ray_circle_2d, ray_obb_2d,
                      ray_sphere, rect_corners, rot, rot_x, sat, to_local)

FREE, HELD, IN_CELL, IN_FLOWER, STAGED, GONE = 0, 1, 2, 3, 4, 5   # GONE: removed from play (hidden)
GRAVITY = 386.1  # in/s^2


def _ray_box(o, d, box):
    """Ray (origin, unit direction) against an axis-aligned box (x0,x1,y0,y1,z0,z1): (distance, outward normal)
    where it enters, or None (also None if the ray starts inside)."""
    tmin, tmax, axis, sign = -1e9, 1e9, 0, 1.0
    for i in range(3):
        lo, hi = box[2 * i], box[2 * i + 1]
        if abs(d[i]) < 1e-12:
            if o[i] < lo or o[i] > hi:
                return None
            continue
        t1, t2 = (lo - o[i]) / d[i], (hi - o[i]) / d[i]
        s = -1.0
        if t1 > t2:
            t1, t2, s = t2, t1, 1.0
        if t1 > tmin:
            tmin, axis, sign = t1, i, s
        tmax = min(tmax, t2)
        if tmin > tmax:
            return None
    if tmin < 0:
        return None
    n = [0.0, 0.0, 0.0]
    n[axis] = sign
    return tmin, tuple(n)


# =========================================================================== HIVE
class Hive:
    def __init__(self, alliance, up_side):
        self.alliance = alliance
        self.cx = G.HIVE_X[alliance]
        self.up_side = up_side                     # +1: rear cell is up, -1: audience cell is up
        self.angle = math.radians(G.HIVE_TILT_DEG) * up_side
        self.tipping = 0.0                         # >0 while animating
        self.tip_from = self.angle
        self.cells = {+1: [], -1: []}              # ball indices held in each cell
        self.tips = []                             # sim times of completed tips

    # local frame: x across, y along the arm (+1 = rear side), z up from pivot
    def to_world(self, lx, ly, lz, angle=None):
        a = self.angle if angle is None else angle
        wy, wz = rot_x(ly, lz, a)
        return self.cx + lx, wy, G.PIVOT_Z + wz

    def to_local(self, x, y, z):
        ly, lz = rot_x(y, z - G.PIVOT_Z, -self.angle)
        return x - self.cx, ly, lz

    def cell_box(self, side):
        """Local box (x0,x1,y0,y1,z0,z1) of a cell."""
        a, b = side * G.CELL_GAP_HALF, side * G.HIVE_ARM_HALF
        y0, y1 = min(a, b), max(a, b)
        return (-G.CELL_WIDTH / 2, G.CELL_WIDTH / 2, y0, y1,
                G.CELL_AXIS_UP - G.CELL_HEIGHT / 2, G.CELL_AXIS_UP + G.CELL_HEIGHT / 2)

    def weight(self, side, kinds):
        return sum(G.KIND_WEIGHT[int(kinds[i])] for i in self.cells[side])

    def slot_local(self, side, k, radius):
        """Where the k-th ball rests inside a cell: rows from the back wall, starting at
        the alliance-side wall."""
        per_row = 5
        layer, idx = divmod(k, per_row * 3)
        row, col = divmod(idx, per_row)
        sx = -1 if self.alliance == "red" else 1
        lx = sx * (G.CELL_WIDTH / 2 - 2.0 - col * 3.7)
        ly = side * (G.CELL_GAP_HALF + 2.0 + row * 3.7)
        lz = G.CELL_AXIS_UP - G.CELL_HEIGHT / 2 + radius + 0.6 + layer * 3.4
        return lx, ly, lz

    def tag_poses(self):
        """World position + outward normal of every AprilTag (bottom of each cell)."""
        out = []
        for side in (+1, -1):
            ly = side * (G.CELL_GAP_HALF + G.CELL_LEN / 2)
            lz = G.CELL_AXIS_UP - G.CELL_HEIGHT / 2 - G.TAG_BELOW_CELL
            for tid, lx in G.hive_tags(self.alliance, side):
                p = self.to_world(lx, ly, lz)
                ny, nz = rot_x(0.0, -1.0, self.angle)
                out.append((tid, p, (0.0, ny, nz)))
        return out


# =========================================================================== FLOWER
class Flower:
    def __init__(self, idx, x, y):
        self.idx = idx
        self.x, self.y = x, y
        self.stack = []          # ball indices bottom -> top

    def heights(self, radius):
        """z centers of each stacked ball."""
        z = 0.4
        out = []
        for i in self.stack:
            r = radius[i]
            out.append(z + r)
            z += 2 * r
        return out, z


# =========================================================================== WORLD
class World:
    def __init__(self):
        self.robots = []
        self.time = 0.0
        self.events = []          # (time, text)
        self.recorder = None      # sim.report.Recorder: notes shots, intakes, bumps for the run report
        self.referee = None       # sim.referee.Referee: calls fouls (set by the Match)
        self.n = 0
        self.test_tags = []       # Test bench: extra AprilTags (id, pos, normal); kept when the field resets
        self.reset_field()

    # ------------------------------------------------------------------ setup
    def log(self, text):
        self.events.append((self.time, text))
        self.events = self.events[-40:]

    def _add_ball(self, kind, pos, state=FREE):
        self.kind.append(kind)
        self.pos.append(list(pos))
        self.state.append(state)
        return len(self.kind) - 1

    def reset_field(self, preload=True):
        self.kind, self.pos, self.state = [], [], []
        self.hives = {"red": Hive("red", -1), "blue": Hive("blue", +1)}
        # the SDK's tag library: where each tag is at the start of the match (it doesn't follow a tipped HIVE)
        self.tag_library = {tid: (p, n) for h in self.hives.values() for tid, p, n in h.tag_poses()}
        self.flowers = [Flower(i, x, y) for i, (x, y) in enumerate(G.FLOWERS)]
        self.staged = {"red": [], "blue": []}       # nectar waiting in the alliance area
        # 4 pollen in each flower
        for f in self.flowers:
            for _ in range(4):
                f.stack.append(self._add_ball(G.POLLEN, (f.x, f.y, 0), IN_FLOWER))
        # 4 pollen in each garden, in a line from the corner closest to the alliance area
        for i in range(4):
            self._add_ball(G.POLLEN, (-72 + 1.5 + i * 2.9, -72 + 1.5, G.POLLEN_R))
            self._add_ball(G.POLLEN, (72 - 1.5 - i * 2.9, 72 - 1.5, G.POLLEN_R))
        # 3 nectar in each upward cell, 5 in each alliance area
        for al, kind in (("red", G.RED_NECTAR), ("blue", G.BLUE_NECTAR)):
            h = self.hives[al]
            for _ in range(3):
                h.cells[h.up_side].append(self._add_ball(kind, (0, 0, 0), IN_CELL))
            sx, sy = G.ALLIANCE_NECTAR_SPOT[al]
            for i in range(5):
                b = self._add_ball(kind, (sx + (i % 2) * 4 - 2, sy + (i - 2) * 4, G.NECTAR_R), STAGED)
                self.staged[al].append(b)
        self.n = len(self.kind)
        self.kind = np.array(self.kind, dtype=int)
        self.pos = np.array(self.pos, dtype=float)
        self.vel = np.zeros((self.n, 3))
        self.state = np.array(self.state, dtype=int)
        self.radius = np.array([G.KIND_RADIUS[int(k)] for k in self.kind])
        self.drag = np.array([G.drag_k(int(k)) for k in self.kind])
        self.no_cell_until = np.zeros(self.n)
        self.no_robot_until = np.zeros(self.n)
        self.owner_robot = -np.ones(self.n, dtype=int)
        for r in self.robots:
            r.reset_pose()
        if preload:
            self.preload_robots()
        self._sync_contained()
        self.events = []
        if self.referee:
            self.referee.reset()

    def random_start(self, rng=None):
        """Put every robot at a random legal start (manual G304): on its own ALLIANCE side,
        its back flat against the perimeter wall and facing straight away from it, not in its LOADING ZONE, the GARDEN
        or near a FLOWER, and not overlapping another robot. Returns True if all robots got a spot."""
        rng = rng or random.Random()
        F = G.FIELD_HALF
        placed, ok_all = [], True

        def box_hits_rect(corners, rect, margin):
            x0, x1, y0, y1 = rect
            rc = [(x0 - margin, y0 - margin), (x1 + margin, y0 - margin),
                  (x1 + margin, y1 + margin), (x0 - margin, y1 + margin)]
            return sat(corners, rc) is not None

        for r in self.robots:
            side = -1 if r.alliance == "red" else 1          # red half is x < 0
            for _ in range(800):
                wall = rng.choice(("alliance", "audience", "back"))
                # back flat against the wall, facing straight away from it (square, like teams set up)
                gap = r.hl + 0.05
                if wall == "alliance":
                    th = 0.0 if side < 0 else math.pi
                    x, y = side * (F - gap), rng.uniform(-F + r.hw, F - r.hw)
                else:
                    sy = -1 if wall == "audience" else 1
                    th = -sy * math.pi / 2
                    x, y = side * rng.uniform(r.hw, F - r.hw), sy * (F - gap)
                cs = obb_corners(x, y, th, r.hl, r.hw)
                xs, ys = [c[0] for c in cs], [c[1] for c in cs]
                if max(xs) > F or min(xs) < -F or max(ys) > F or min(ys) < -F:
                    continue                                 # off the field (corner of two walls)
                if (side < 0 and max(xs) > 0) or (side > 0 and min(xs) < 0):
                    continue                                 # G304.A: fully on its own side
                if box_hits_rect(cs, G.LOADING_ZONE[r.alliance], 0.5):
                    continue                                 # G304.E: not in the LOADING ZONE
                if any(box_hits_rect(cs, g, 1.0) for g in G.GARDEN.values()):
                    continue                                 # keep off the GARDEN pollen
                if any(obb_circle_push(x, y, th, r.hl, r.hw, f.x, f.y, G.FLOWER_TUBE_R + 4.0) for f in self.flowers):
                    continue                                 # G304.D: not touching a FLOWER
                if any(sat(cs, obb_corners(o.x, o.y, o.th, o.hl + 1, o.hw + 1)) for o in placed):
                    continue                                 # not on top of another robot
                break
            else:
                ok_all = False
                continue
            r.set_pose(x, y, th)
            r.power_up_sensors()                              # a real IMU reads 0 at power-up
            r.left_wall_ever = False
            placed.append(r)
        self.preload_robots()
        return ok_all

    def preload_robots(self):
        """4 pre-load pollen per robot (10.3.1). Extra robots share the same rule.
        Balls the robots were holding are reused (or taken out of play), so a robot reset never leaves
        its old balls hanging in the air where it used to be."""
        held = [int(b) for b in np.nonzero(self.state == HELD)[0]]
        spare = [b for b in held if self.kind[b] == G.POLLEN]
        for b in held:
            if self.kind[b] != G.POLLEN:
                self.state[b] = GONE
        for r in self.robots:
            r.stored = []
            for _ in range(4):
                b = spare.pop(0) if spare else self._new_ball(G.POLLEN)
                self.state[b] = HELD
                self.owner_robot[b] = r.id
                r.stored.append(b)
        for b in spare:
            self.state[b] = GONE
            self.pos[b] = (0.0, 0.0, -50.0)
        self._sync_contained()

    def _new_ball(self, kind):
        self.kind = np.append(self.kind, kind)
        self.pos = np.vstack([self.pos, [0, 0, 0]])
        self.vel = np.vstack([self.vel, [0, 0, 0]])
        self.state = np.append(self.state, FREE)
        self.radius = np.append(self.radius, G.KIND_RADIUS[kind])
        self.drag = np.append(self.drag, G.drag_k(kind))
        self.no_cell_until = np.append(self.no_cell_until, 0.0)
        self.no_robot_until = np.append(self.no_robot_until, 0.0)
        self.owner_robot = np.append(self.owner_robot, -1)
        self.n += 1
        return self.n - 1

    def add_robot(self, robot):
        robot.id = len(self.robots)
        self.robots.append(robot)

    # ------------------------------------------------------------------ human player
    def enter_nectar(self, alliance):
        if not self.staged[alliance]:
            return False
        b = self.staged[alliance].pop(0)
        x0, x1, y0, y1 = G.LOADING_ZONE[alliance]
        self.state[b] = FREE
        self.pos[b] = [(x0 + x1) / 2 + random.uniform(-1, 1), (y0 + y1) / 2 + random.uniform(-3, 3), G.NECTAR_R]
        self.vel[b] = 0
        self.log(f"{alliance} human player entered a NECTAR")
        return True

    # ------------------------------------------------------------------ main step
    def step(self, dt):
        self.time += dt
        for r in self.robots:
            prev = (r.x, r.y, r.th)
            r.drive_step(dt)
            self._robot_collisions(r)
            r.after_collisions(dt, prev)
            if not r.touching_wall():
                r.left_wall_ever = True
        self._robot_robot()
        for r in self.robots:
            self._mechanisms(r, dt)
            if getattr(r, "cam_frames", None):
                camera_tick(self, r)         # cameras the code opened keep taking frames
        self._hives(dt)
        self._balls(dt)
        self._sync_contained()
        if self.referee:
            self.referee.step(dt)
        if self.recorder:
            self.recorder.on_step(self)

    # ------------------------------------------------------------------ robots
    def static_circles(self, h):
        """Obstacles at height h as (x, y, r): flowers and hive legs (they never move: cached)."""
        cache = self.__dict__.setdefault("_circles_cache", {})
        key = round(float(h), 1)
        if key in cache:
            return cache[key]
        out = [(f.x, f.y, G.FLOWER_TUBE_R) for f in self.flowers]
        # sample the leaning legs between the floor and height h
        for hh in np.linspace(0, min(h, G.PIVOT_Z - 2), 6):
            for (x, y) in G.hive_leg_points(hh):
                out.append((x, y, 0.9))
        cache[key] = out
        return out

    def _robot_collisions(self, r):
        pushed = {}
        speed = math.hypot(r.vx, r.vy)
        nf = len(self.flowers)
        circles = self.static_circles(r.height)
        reach = math.hypot(r.hl, r.hw)
        for _ in range(3):
            for i, (cx, cy, cr) in enumerate(circles):
                if abs(cx - r.x) > reach + cr or abs(cy - r.y) > reach + cr:
                    continue
                p = obb_circle_push(r.x, r.y, r.th, r.hl, r.hw, cx, cy, cr)
                if p:
                    r.x += p[0] * p[2]
                    r.y += p[1] * p[2]
                    what = "a FLOWER" if i < nf else "a HIVE leg"
                    pushed[what] = pushed.get(what, 0.0) + abs(p[2])
            for bar in G.FRAME_BARS:                       # the bars on the floor between the HIVE legs
                if bar[0] - reach < r.x < bar[1] + reach and bar[2] - reach < r.y < bar[3] + reach:
                    m = sat(r.corners(), rect_corners(bar))
                    if m:
                        r.x += m[0] * m[2]
                        r.y += m[1] * m[2]
                        pushed["a HIVE leg"] = pushed.get("a HIVE leg", 0.0) + m[2]
            x0, y0 = r.x, r.y
            # walls
            cs = r.corners()
            lim = G.FIELD_HALF
            mx = max(c[0] for c in cs)
            if mx > lim:
                r.x -= mx - lim
            mn = min(c[0] for c in cs)
            if mn < -lim:
                r.x += -lim - mn
            my = max(c[1] for c in cs)
            if my > lim:
                r.y -= my - lim
            mny = min(c[1] for c in cs)
            if mny < -lim:
                r.y += -lim - mny
            w = math.hypot(r.x - x0, r.y - y0)
            if w > 0:
                pushed["the field wall"] = pushed.get("the field wall", 0.0) + w
        if self.recorder and not r.dummy:
            for what, amt in pushed.items():
                if amt > 0.005:
                    self.recorder.on_contact(self, r, what, amt)
        if self.referee:
            for what, amt in pushed.items():
                if amt > 0.005:
                    self.referee.on_static_contact(r, what, speed)

    def _robot_robot(self):
        rs = self.robots
        for i in range(len(rs)):
            for j in range(i + 1, len(rs)):
                a, b = rs[i], rs[j]
                m = sat(a.corners(), b.corners())
                if m:
                    nx, ny, d = m
                    if self.referee:
                        self.referee.on_robot_contact(a, b)
                    wa = 0.0 if a.dummy and not b.dummy else 0.5
                    if b.dummy and not a.dummy:
                        wa = 1.0
                    if a.dummy and b.dummy:
                        wa = 0.5
                    a.x += nx * d * wa
                    a.y += ny * d * wa
                    b.x -= nx * d * (1 - wa)
                    b.y -= ny * d * (1 - wa)

    def _mechanisms(self, r, dt):
        for c in r.components:
            st = r.mech.get(c["name"])
            if st is None:
                continue
            st["cooldown"] = max(0.0, st["cooldown"] - dt)
            if c["type"] == "intake":
                self._intake(r, c, st)
            elif c["type"] == "launcher":
                self._launcher(r, c, st)

    def _intake(self, r, c, st):
        p = r.motor_speed(c.get("motor", ""))           # how fast the roller really turns
        if abs(p) < 0.15:
            return
        (ix, iy, iz), d = r.comp_world(c)
        cap = int(c.get("capacity", 5))
        if p > 0:
            if len(r.stored) >= cap or st["cooldown"] > 0:
                return
            half_w = float(c.get("width", 12)) / 2
            # optional side wheels on CR servos (e.g. the goBILDA StarterBot corner wheels) widen the
            # intake while they spin, so it can pull balls out of corners
            for sv in c.get("assist_servos", []) or []:
                ss = r.servos.get(sv)
                if ss is None:
                    continue
                # a CR servo configured as a plain Servo spins with (position - 0.5): 1.0 = full speed
                pw = ss.phys_power if ss.continuous else 2 * ((ss.commanded if ss.commanded is not None else 0.5) - 0.5)
                if abs(pw) > 0.3:
                    half_w += float(c.get("assist_reach", 3.0)) / 2
            yaw = r.th + math.radians(c.get("yaw", 0))
            # balls on the floor in front of the intake
            best, bestd = None, 1e9
            for b in np.nonzero(self.state == FREE)[0]:
                bx, by, bz = self.pos[b]
                if bz > iz + 4 + self.radius[b]:
                    continue
                lx, ly = rot(bx - ix, by - iy, -yaw)
                if -2.5 <= lx <= 3.0 + self.radius[b] and abs(ly) <= half_w:
                    if lx < bestd:
                        best, bestd = b, lx
            if best is not None:
                self.state[best] = HELD
                self.owner_robot[best] = r.id
                r.stored.append(int(best))
                if self.recorder:
                    self.recorder.on_intake(self, r, best, "the floor")
                if self.referee:
                    self.referee.on_intake(r, best)
                st["cooldown"] = 0.12 / max(0.3, p)
                return
            # pull pollen from the bottom of a flower (retrieval opening)
            for f in self.flowers:
                if f.stack and math.hypot(f.x - ix, f.y - iy) < G.FLOWER_TUBE_R + 3.5 and iz < 5:
                    b = f.stack[0]
                    if self.kind[b] == G.POLLEN:
                        f.stack.pop(0)
                        self.state[b] = HELD
                        self.owner_robot[b] = r.id
                        r.stored.append(b)
                        if self.recorder:
                            self.recorder.on_intake(self, r, b, "a FLOWER")
                        st["cooldown"] = 0.35
                        return
        else:  # reverse: spit one ball out the front
            if r.stored and st["cooldown"] <= 0:
                b = r.stored.pop(0)
                self._release(b, (ix + d[0] * 3, iy + d[1] * 3, max(iz, self.radius[b])),
                              (d[0] * 40 + r.vx, d[1] * 40 + r.vy, 0))
                st["cooldown"] = 0.25

    def _launcher(self, r, c, st):
        feeder = c.get("feeder", "")
        s = r.servos.get(feeder) if feeder else None
        fire = False
        if s is not None and s.continuous:
            # continuous feeder (e.g. a "windmill" on a CR servo): feeds a ball every feed_interval
            # seconds while it spins
            pw = abs(s.phys_power)
            if pw > 0.3 and st["cooldown"] <= 0:
                fire = True
        elif s is not None:
            val = s.phys
            if val > 0.5 and st["last_feed"] <= 0.5:
                fire = True
            st["last_feed"] = val
        else:  # no feeder configured: fire automatically while the flywheel is fast
            fire = r.flywheel_ratio(c) > 0.5 and st["cooldown"] <= 0
        if not fire or not r.stored:
            return
        b = r.stored.pop(0)
        (lx, ly, lz), _ = r.comp_world(c)
        yaw = r.th + math.radians(c.get("yaw", 0))
        pitch = r.launcher_pitch(c)
        speed = float(c.get("max_speed", 300)) * r.flywheel_ratio(c)
        fly = r.motors.get(c.get("motor", ""))
        tps_before = abs(fly.raw_tps) if fly else None
        v = (math.cos(pitch) * math.cos(yaw) * speed + r.vx,
             math.cos(pitch) * math.sin(yaw) * speed + r.vy,
             math.sin(pitch) * speed)
        self._release(b, (lx, ly, lz), v)
        if self.recorder:
            m = r.motors.get(c.get("motor", ""))
            fw = None
            if m:
                fw = {"motor": m.name, "tps": round(tps_before, 1), "max_tps": round(m.max_tps, 1),
                      "ratio_of_max": round(r.flywheel_ratio(c), 3), "power_set": round(m.power, 3),
                      "target_tps_set": None if m.target_velocity is None else round(m.target_velocity, 1),
                      "mode": m.mode}
            self.recorder.on_launch(self, r, c, b, (lx, ly, lz), v, {
                "pitch_deg": math.degrees(pitch), "yaw_deg": math.degrees(yaw), "flywheel": fw})
        # the ball takes energy from the flywheel: it slows down and the motor has to spin back up
        if fly is not None:
            fly.raw_tps *= 1.0 - max(0.0, min(0.9, float(c.get("shot_slowdown", 0.15))))
        st["cooldown"] = float(c.get("feed_interval", 0.25))
        if s is not None and s.continuous:
            st["cooldown"] /= max(0.3, abs(s.phys_power))

    def test_fire(self, r, c, tps):
        """Shot tuner: launch one ball now at a given flywheel speed (ticks/s), without the feeder.
        Uses a stored ball, or a fresh POLLEN if the robot is empty."""
        from .shot_tuner import speed_for_tps
        if r.stored:
            b = r.stored.pop(0)
        else:
            b = self._new_ball(G.POLLEN)
            self.state[b] = HELD
        (lx, ly, lz), _ = r.comp_world(c)
        yaw = r.th + math.radians(c.get("yaw", 0))
        pitch = r.launcher_pitch(c)
        speed = speed_for_tps(r, c, tps)
        v = (math.cos(pitch) * math.cos(yaw) * speed + r.vx,
             math.cos(pitch) * math.sin(yaw) * speed + r.vy,
             math.sin(pitch) * speed)
        self.pos[b] = (lx, ly, lz)
        self._release(b, (lx, ly, lz), v)
        if self.recorder:
            m = r.motors.get(c.get("motor", ""))
            fw = {"motor": m.name, "tps": round(tps, 1), "max_tps": round(m.max_tps, 1),
                  "ratio_of_max": round(tps / max(1.0, m.max_tps), 3), "power_set": None,
                  "target_tps_set": round(tps, 1), "mode": "shot tuner"} if m else None
            self.recorder.on_launch(self, r, c, b, (lx, ly, lz), v, {
                "pitch_deg": math.degrees(pitch), "yaw_deg": math.degrees(yaw), "flywheel": fw})
        return b

    def _release(self, b, p, v):
        if self.state[b] == HELD:
            self.no_robot_until[b] = self.time + 0.3   # don't hit the robot that just shot it
        self.state[b] = FREE
        self.owner_robot[b] = -1
        self.pos[b] = p
        self.vel[b] = v

    # ------------------------------------------------------------------ hives
    def _hives(self, dt):
        for h in self.hives.values():
            if h.tipping > 0:
                h.tipping = max(0.0, h.tipping - dt)
                t = 1 - h.tipping / G.HIVE_TIP_TIME
                t = t * t * (3 - 2 * t)
                target = -h.tip_from
                h.angle = h.tip_from + (target - h.tip_from) * t
                if h.tipping == 0:
                    old = h.up_side
                    h.up_side = -old
                    h.angle = target
                    h.tips.append(self.time)
                    self.log(f"{h.alliance.upper()} HIVE TIPPED! ({len(h.tips)} total)")
                    # whatever was in the cell that went down spills out
                    for k, b in enumerate(h.cells[old]):
                        lx, ly, lz = h.slot_local(old, k, self.radius[b])
                        p = h.to_world(lx, ly, lz)
                        vy, vz = rot_x(old * 30.0, -10.0, h.angle)
                        self._release(b, p, (random.uniform(-5, 5), vy, vz))
                        self.no_cell_until[b] = self.time + 1.0
                    h.cells[old] = []
                    self.on_tip(h)
            elif h.weight(h.up_side, self.kind) >= G.HIVE_TIP_WEIGHT:
                h.tipping = G.HIVE_TIP_TIME
                h.tip_from = h.angle

    def on_tip(self, hive):
        """Hook used by the match controller (unlocks NECTAR for the human player)."""
        pass

    # ------------------------------------------------------------------ balls
    def _balls(self, dt):
        free_all = np.nonzero(self.state == FREE)[0]
        if len(free_all) == 0:
            return
        # balls lying still on the floor, away from every robot, are asleep: they skip the physics
        # (another ball rolling into them wakes them up)
        P0, V0, R0 = self.pos[free_all], self.vel[free_all], self.radius[free_all]
        awake = (np.abs(V0).sum(1) > 1e-6) | (P0[:, 2] > R0 + 0.06)
        for rbt in self.robots:
            reach = math.hypot(rbt.hl, rbt.hw) + 8.0 + math.hypot(rbt.vx, rbt.vy) * 0.1
            awake |= np.hypot(P0[:, 0] - rbt.x, P0[:, 1] - rbt.y) < reach
        if awake.any() and not awake.all():
            m = P0[awake]
            near = np.zeros(len(free_all), bool)
            for q in m:
                near |= np.hypot(P0[:, 0] - q[0], P0[:, 1] - q[1]) < 12.0
            awake |= near
        free = free_all[awake]
        if len(free) == 0:
            return
        P, V, R = self.pos, self.vel, self.radius
        prev = P[free].copy()
        V[free, 2] -= GRAVITY * dt
        P[free] += V[free] * dt
        # floor
        r = R[free]
        z = P[free, 2]
        low = z < r
        if low.any():
            idx = free[low]
            P[idx, 2] = R[idx]
            vz = V[idx, 2]
            V[idx, 2] = np.where(vz < -15, -vz * 0.45, 0.0)
        on_floor = P[free, 2] <= R[free] + 0.05
        # rolling resistance on foam tiles
        fr = free[on_floor]
        V[fr, 0:2] *= max(0.0, 1.0 - 1.6 * dt)
        slow = np.hypot(V[fr, 0], V[fr, 1]) < 0.4
        V[fr[slow], 0:2] = 0.0
        # air drag: quadratic in speed (only matters in flight; rolling balls are slow)
        spd = np.linalg.norm(V[free], axis=1)
        V[free] *= np.maximum(0.0, 1.0 - self.drag[free] * spd * dt)[:, None]
        # walls (only below the wall top)
        lim = G.FIELD_HALF
        for ax in (0, 1):
            over = (P[free, ax] > lim - R[free]) & (P[free, 2] < G.WALL_HEIGHT + R[free])
            idx = free[over]
            P[idx, ax] = lim - R[idx]
            V[idx, ax] = -np.abs(V[idx, ax]) * 0.5
            under = (P[free, ax] < -lim + R[free]) & (P[free, 2] < G.WALL_HEIGHT + R[free])
            idx = free[under]
            P[idx, ax] = -lim + R[idx]
            V[idx, ax] = np.abs(V[idx, ax]) * 0.5
        # anything flying out of the field over the wall lands outside: keep it inside for simplicity
        P[free, 0:2] = np.clip(P[free, 0:2], -lim - 30, lim + 30)

        for k, b in enumerate(free):
            self._ball_static(b, prev[k])
        self._ball_ball(free)
        for rbt in self.robots:
            self._ball_robot(rbt, free, dt)

    def _ball_static(self, b, prev):
        P, V = self.pos, self.vel
        x, y, z = P[b]
        rb = self.radius[b]
        # flowers
        for f in self.flowers:
            dx, dy = x - f.x, y - f.y
            d = math.hypot(dx, dy)
            if d < G.FLOWER_OPEN_R + 0.6 and G.FLOWER_TOP_Z - 3 < z < G.FLOWER_TOP_Z + 2 and V[b, 2] < 0:
                _, top = f.heights(self.radius)
                if top + 2 * rb <= G.FLOWER_TOP_Z + rb + 0.5:
                    f.stack.append(int(b))
                    self.state[b] = IN_FLOWER
                    if self.referee:
                        self.referee.on_flower(b)
                    return
            if z < G.FLOWER_TOP_Z + 1.3 and d < G.FLOWER_TUBE_R + rb:
                if d < 1e-6:
                    dx, dy, d = 1.0, 0.0, 1.0
                push = G.FLOWER_TUBE_R + rb - d
                P[b, 0] += dx / d * push
                P[b, 1] += dy / d * push
                vn = (V[b, 0] * dx + V[b, 1] * dy) / d
                if vn < 0:
                    V[b, 0] -= 1.5 * vn * dx / d
                    V[b, 1] -= 1.5 * vn * dy / d
        # hive legs (thin poles)
        if z < G.PIVOT_Z:
            for (lx, ly) in G.hive_leg_points(z):
                dx, dy = x - lx, y - ly
                d = math.hypot(dx, dy)
                if d < rb + 0.8 and d > 1e-6:
                    push = rb + 0.8 - d
                    P[b, 0] += dx / d * push
                    P[b, 1] += dy / d * push
                    vn = (V[b, 0] * dx + V[b, 1] * dy) / d
                    if vn < 0:
                        V[b, 0] -= 1.5 * vn * dx / d
                        V[b, 1] -= 1.5 * vn * dy / d
            if z < G.FRAME_BAR_H + rb and abs(abs(x) - G.FRAME_LEG_X) < rb + 0.5 and abs(y) < G.FRAME_HALF_Y + rb:
                self._ball_bar(b, prev)
        # cells
        if z > 25:
            for h in self.hives.values():
                lx, ly, lz = h.to_local(x, y, z)
                for side in (+1, -1):
                    x0, x1, y0, y1, z0, z1 = h.cell_box(side)
                    if x0 < lx < x1 and y0 < ly < y1 and z0 < lz < z1:
                        if self.time < self.no_cell_until[b]:
                            continue
                        plx, ply, plz = h.to_local(*prev)
                        came_through_opening = side * ply >= G.HIVE_ARM_HALF - 1.0
                        if side == h.up_side and came_through_opening and h.tipping == 0:
                            h.cells[side].append(int(b))
                            self.state[b] = IN_CELL
                            return
                        # solid wall: bounce back
                        P[b] = prev
                        V[b] *= -0.3
                        return

    def _ball_bar(self, b, prev):
        """A ball against the bar on the floor between two HIVE legs: pushed out to its nearest side or its top."""
        P, V, rb = self.pos, self.vel, self.radius[b]
        x0, x1, y0, y1 = G.FRAME_BARS[1 if P[b, 0] > 0 else 0]
        x, y, z = (float(v) for v in P[b])
        dx, dy, dz = x - max(x0, min(x1, x)), y - max(y0, min(y1, y)), z - min(G.FRAME_BAR_H, z)
        d = math.sqrt(dx * dx + dy * dy + dz * dz)
        if d >= rb:
            return
        if d < 1e-6:                                       # its middle is inside: back to the side it came from
            dx, dy, dz, d = (1.0 if prev[0] > (x0 + x1) / 2 else -1.0), 0.0, 0.0, 1.0
            P[b, 0] = x1 + rb if dx > 0 else x0 - rb
        else:
            for k, v in enumerate((dx, dy, dz)):
                P[b, k] += v / d * (rb - d)
        n = np.array([dx / d, dy / d, dz / d])
        vn = float(np.dot(V[b], n))
        if vn < 0:
            V[b] -= 1.5 * vn * n

    def _ball_ball(self, free):
        if len(free) < 2:
            return
        P = self.pos[free]
        R = self.radius[free]
        diff = P[:, None, :] - P[None, :, :]
        dist = np.sqrt((diff ** 2).sum(-1)) + np.eye(len(free)) * 1e6
        rr = R[:, None] + R[None, :]
        ii, jj = np.nonzero(np.triu(dist < rr, 1))
        for i, j in zip(ii, jj):
            a, b = free[i], free[j]
            d = dist[i, j]
            n = diff[i, j] / max(d, 1e-6)
            overlap = rr[i, j] - d
            ma, mb = R[i] ** 3, R[j] ** 3
            ta, tb = mb / (ma + mb), ma / (ma + mb)
            self.pos[a] += n * overlap * ta
            self.pos[b] -= n * overlap * tb
            rel = np.dot(self.vel[a] - self.vel[b], n)
            if rel < 0:
                imp = -(1 + 0.4) * rel
                self.vel[a] += n * imp * ta
                self.vel[b] -= n * imp * tb

    def _ball_robot(self, r, free, dt):
        for b in free:
            if self.state[b] != FREE or self.time < self.no_robot_until[b]:
                continue
            x, y, z = self.pos[b]
            rb = self.radius[b]
            if z - rb > r.height:
                continue
            p = obb_circle_push(r.x, r.y, r.th, r.hl, r.hw, x, y, rb)
            if not p:
                continue
            nx, ny, d = -p[0], -p[1], p[2]     # direction to push the BALL
            self.pos[b, 0] += nx * d
            self.pos[b, 1] += ny * d
            # velocity of the robot surface at the contact
            cx, cy = x - r.x, y - r.y
            svx, svy = r.vx - r.w * cy, r.vy + r.w * cx
            rel = (self.vel[b, 0] - svx) * nx + (self.vel[b, 1] - svy) * ny
            if rel < 0:
                self.vel[b, 0] -= 1.3 * rel * nx
                self.vel[b, 1] -= 1.3 * rel * ny

    # ------------------------------------------------------------------ positions of contained balls
    def _sync_contained(self):
        # balls in HIVE cells and FLOWERS only move when those change: skip them when nothing did
        key = (tuple((h.angle, tuple(h.cells[1]), tuple(h.cells[-1])) for h in self.hives.values()),
               tuple(tuple(f.stack) for f in self.flowers), id(self.pos))
        if key != getattr(self, "_contained_key", None):
            self._contained_key = key
            for h in self.hives.values():
                for side in (+1, -1):
                    for k, b in enumerate(h.cells[side]):
                        self.pos[b] = h.to_world(*h.slot_local(side, k, self.radius[b]))
                        self.vel[b] = 0
            for f in self.flowers:
                zs, _ = f.heights(self.radius)
                for b, z in zip(f.stack, zs):
                    self.pos[b] = [f.x, f.y, z]
                    self.vel[b] = 0
        for r in self.robots:
            for k, b in enumerate(r.stored):
                self.pos[b] = r.to_world(*self._storage_slot(r, k, self.radius[b]))
                self.vel[b] = 0

    def _storage_slot(self, r, k, rb):
        """Where the k-th stored ball sits inside the robot (robot frame). With an intake and a launcher
        the balls queue on a ramp from the launcher (ball 0 = next to fire) back toward the intake."""
        comps = r.cfg.get("components", [])
        la = next((c for c in comps if c.get("type") == "launcher"), None)
        it = next((c for c in comps if c.get("type") == "intake"), None)
        if la is None or it is None:
            per_row = 3
            row, col = divmod(k, per_row)
            return (-r.hl * 0.3 + (col - 1) * (2 * rb + 0.3), (row - 0.5) * (2 * rb + 0.3), rb + 1.5)
        (ax, ay, az), (bx, by, bz) = la.get("pos", (0, 0, 0)), it.get("pos", (0, 0, 0))
        length = max(1e-6, math.hypot(bx - ax, by - ay))
        gap = 2 * rb + 0.3
        fit = max(1, int(length // gap))
        cap = max([int(c.get("capacity", 5)) for c in comps if c.get("type") == "intake"] or [5])
        lanes = max(1, min(-(-cap // fit), int((2 * r.hw - 2) // gap)))     # side by side before stacking
        lane_layer, i = divmod(k, fit)
        layer, lane = divmod(lane_layer, lanes)
        t = min(1.0, (i + 0.5) * gap / length)
        ux, uy = (bx - ax) / length, (by - ay) / length
        off = (lane - (lanes - 1) / 2) * gap               # sideways, across the ramp
        x = ax + (bx - ax) * t - uy * off
        y = ay + (by - ay) * t + ux * off
        lim, limy = r.hl - rb - 0.3, r.hw - rb - 0.3
        x, y = max(-lim, min(lim, x)), max(-limy, min(limy, y))
        z_lo, z_hi = self.storage_ramp_z(r, rb, az, bz)
        z = z_hi + (z_lo - z_hi) * t + layer * 2 * rb
        return (x, y, z)

    @staticmethod
    def storage_ramp_z(r, rb, launcher_z, intake_z):
        """Height of the ball centers at the intake end and at the launcher end of the storage ramp.
        Kept in the lower part of the robot, so a launcher mounted on top doesn't lift the balls up
        into the air."""
        z_lo = max(rb + 0.5, intake_z + rb * 0.5)
        z_hi = max(z_lo, min(launcher_z - rb - 0.5, r.height * 0.5))
        return z_lo, z_hi

    # ------------------------------------------------------------------ sensors
    # How much infrared light each surface sends back (0-1), for the distance sensors. Estimates, not measured.
    REFLECT = {"wall": 0.7, "floor": 0.35, "flower": 0.6, "hive leg": 0.5, "hive": 0.6, "robot": 0.5}

    def ray_hit(self, o, d, max_dist=400.0, ignore_robot=None, include_balls=True):
        """Like raycast, but also against the HIVE cells, and returns (distance, surface normal, reflectance,
        what) of the nearest hit, or None. o, d: origin and unit direction (field frame, inches)."""
        best = None
        ox, oy, oz = o
        dx, dy, dz = d
        R = self.REFLECT

        def take(t, n, refl, what):
            nonlocal best
            if 0 <= t < (best[0] if best else max_dist):
                best = (t, n, refl, what)
        lim = G.FIELD_HALF
        if abs(dx) > 1e-9:
            for wall in (lim, -lim):
                t = (wall - ox) / dx
                if 0 <= oz + dz * t <= G.WALL_HEIGHT:
                    take(t, (-math.copysign(1.0, wall), 0.0, 0.0), R["wall"], "wall")
        if abs(dy) > 1e-9:
            for wall in (lim, -lim):
                t = (wall - oy) / dy
                if 0 <= oz + dz * t <= G.WALL_HEIGHT:
                    take(t, (0.0, -math.copysign(1.0, wall), 0.0), R["wall"], "wall")
        if dz < -1e-9:
            take(-oz / dz, (0.0, 0.0, 1.0), R["floor"], "floor")
        hn = math.hypot(dx, dy)
        if hn > 1e-6:
            ux, uy = dx / hn, dy / hn

            def cyl(cx, cy, r, ztop, refl, what):
                t2 = ray_circle_2d(ox, oy, ux, uy, cx, cy, r)
                if t2 is not None:
                    t = t2 / hn
                    if 0 <= oz + dz * t <= ztop:
                        hx, hy = ox + dx * t - cx, oy + dy * t - cy
                        n = math.hypot(hx, hy) or 1.0
                        take(t, (hx / n, hy / n, 0.0), refl, what)
            for f in self.flowers:
                cyl(f.x, f.y, G.FLOWER_TUBE_R, G.FLOWER_TOP_Z + 1, R["flower"], "flower")
            for (lx, ly) in G.hive_leg_points(max(0.0, oz)):
                cyl(lx, ly, 0.9, G.PIVOT_Z, R["hive leg"], "hive leg")
            for x0, x1, y0, y1 in G.FRAME_BARS:
                hit = _ray_box(o, d, (x0, x1, y0, y1, 0.0, G.FRAME_BAR_H))
                if hit:
                    take(hit[0], hit[1], R["hive leg"], "hive leg")
            for r in self.robots:
                if r is ignore_robot:
                    continue
                hit = _ray_box(to_local(ox, oy, r.x, r.y, r.th) + (oz,), rot(dx, dy, -r.th) + (dz,),
                               (-r.hl, r.hl, -r.hw, r.hw, 0.0, r.height))
                if hit:
                    nx, ny = rot(hit[1][0], hit[1][1], r.th)
                    take(hit[0], (nx, ny, hit[1][2]), R["robot"], "robot")
        for h in self.hives.values():                   # the two cells: tilted boxes
            lo = h.to_local(ox, oy, oz)
            ly, lz = rot_x(dy, dz, -h.angle)
            for side in (+1, -1):
                hit = _ray_box(lo, (dx, ly, lz), h.cell_box(side))
                if hit:
                    ny, nz = rot_x(hit[1][1], hit[1][2], h.angle)
                    take(hit[0], (hit[1][0], ny, nz), R["hive"], "HIVE")
        if include_balls:
            for b in np.nonzero(self.state == FREE)[0]:
                t = ray_sphere(o, d, self.pos[b], self.radius[b])
                if t is not None and (best is None or t < best[0]) and t < max_dist:
                    c = self.pos[b]
                    n = [ox + dx * t - c[0], oy + dy * t - c[1], oz + dz * t - c[2]]
                    k = math.sqrt(sum(v * v for v in n)) or 1.0
                    take(t, (n[0] / k, n[1] / k, n[2] / k), sum(self.ball_color(b)) / 3, "ball")
        return best

    def raycast(self, o, d, max_dist=400.0, ignore_robot=None, include_balls=True):
        """3D ray against walls, floor, flowers, hive legs, robots and balls. Returns distance or None."""
        best = max_dist
        ox, oy, oz = o
        dx, dy, dz = d
        lim = G.FIELD_HALF
        # walls
        for axis, comp_o, comp_d in ((0, ox, dx), (1, oy, dy)):
            for wall in (lim, -lim):
                if abs(comp_d) > 1e-9:
                    t = (wall - comp_o) / comp_d
                    if 0 <= t < best and 0 <= oz + dz * t <= G.WALL_HEIGHT:
                        best = t
        # floor
        if dz < -1e-9:
            t = -oz / dz
            if 0 <= t < best:
                best = t
        # flowers and legs (vertical cylinders), only in 2D
        hn = math.hypot(dx, dy)
        if hn > 1e-6:
            ux, uy = dx / hn, dy / hn
            for f in self.flowers:
                t2 = ray_circle_2d(ox, oy, ux, uy, f.x, f.y, G.FLOWER_TUBE_R)
                if t2 is not None:
                    t = t2 / hn
                    if t < best and 0 <= oz + dz * t <= G.FLOWER_TOP_Z + 1:
                        best = t
            for (lx, ly) in G.hive_leg_points(max(0.0, oz)):
                t2 = ray_circle_2d(ox, oy, ux, uy, lx, ly, 0.9)
                if t2 is not None and t2 / hn < best:
                    best = t2 / hn
            for x0, x1, y0, y1 in G.FRAME_BARS:
                hit = _ray_box(o, d, (x0, x1, y0, y1, 0.0, G.FRAME_BAR_H))
                if hit and 0 <= hit[0] < best:
                    best = hit[0]
            for r in self.robots:
                if r is ignore_robot:
                    continue
                t2 = ray_obb_2d(ox, oy, ux, uy, r.x, r.y, r.th, r.hl, r.hw)
                if t2 is not None:
                    t = t2 / hn
                    if t < best and 0 <= oz + dz * t <= r.height:
                        best = t
        if include_balls:
            for b in np.nonzero(self.state == FREE)[0]:
                t = ray_sphere(o, d, self.pos[b], self.radius[b])
                if t is not None and t < best:
                    best = t
        return best if best < max_dist else None

    def all_tags(self):
        """Every AprilTag on the field: (id, position, face direction)."""
        out = []
        for h in self.hives.values():
            out.extend(h.tag_poses())
        out.extend(self.test_tags)
        return out

    def spawn_ball(self, kind, x, y, z=None):
        """Test bench: put a new ball on the field (at rest)."""
        b = self._new_ball(kind)
        self.pos[b] = (x, y, self.radius[b] if z is None else z)
        self.vel[b] = (0.0, 0.0, 0.0)
        return b

    def ball_near(self, p, radius):
        """Index of a ball whose surface is within `radius` of point p (free or in a flower/cell)."""
        best, bd = None, 1e9
        for b in range(self.n):
            if self.state[b] in (HELD, STAGED):
                continue
            dd = np.linalg.norm(self.pos[b] - np.array(p)) - self.radius[b]
            if dd < radius and dd < bd:
                best, bd = b, dd
        return best, bd

    def floor_color(self, x, y):
        """RGB 0..1 of the floor under (x, y): tape lines or grey tile."""
        for al, rect in list(G.LOADING_ZONE.items()) + list(G.GARDEN.items()):
            x0, x1, y0, y1 = rect
            if G.rect_contains(rect, x, y):
                inner = (x0 + 2 < x < x1 - 2) and (y0 + 2 < y < y1 - 2)
                if not inner or rect in G.GARDEN.values():
                    return (0.85, 0.1, 0.1) if al == "red" else (0.1, 0.3, 0.9)
        return (0.45, 0.45, 0.47)

    def ball_color(self, b):
        k = self.kind[b]
        return {G.POLLEN: (0.95, 0.85, 0.1), G.RED_NECTAR: (0.9, 0.1, 0.1), G.BLUE_NECTAR: (0.1, 0.2, 0.95)}[int(k)]

    # ------------------------------------------------------------------ scoring
    def flower_status(self, f):
        """Scored balls in a flower, owner and bottom-nectar alliance."""
        zs, _ = f.heights(self.radius)
        scored = [b for b, z in zip(f.stack, zs) if z + self.radius[b] > G.FLOWER_MID_Z]
        nectar = [b for b in scored if self.kind[b] != G.POLLEN]
        col = lambda b: "red" if self.kind[b] == G.RED_NECTAR else "blue"
        owner = col(nectar[-1]) if nectar else None
        bottom = col(nectar[0]) if nectar else None
        return scored, owner, bottom

    def garden_counts(self):
        out = {"red": 0, "blue": 0}
        for b in np.nonzero(self.state == FREE)[0]:
            x, y, z = self.pos[b]
            if z > self.radius[b] + 1.0:
                continue
            for al, rect in G.GARDEN.items():
                if G.rect_contains(rect, x, y, margin=self.radius[b]):
                    out[al] += 1
        return out

    def robot_in_zone(self, r, alliance=None):
        return quad_overlaps_rect(r.corners(), G.LOADING_ZONE[alliance or r.alliance])
