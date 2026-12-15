"""Data for the 3D overlays: what the robot's sensors see (distance beams, camera views, AprilTags in
view) and where the robot's code thinks the robot is (read from its telemetry or its odometry device).
Pure Python, so the same numbers can be recorded into a replay and drawn later."""
import math
import re

from . import geometry as G
from .hardware import camera_view

# colors used by the overlay (index -> name); the app maps them to real colors
BEAM, BEAM_FAR, CAM, TAG, TOUCH = 0, 1, 2, 3, 4

FRAMES = ("A1 corner", "field center")


def _r(v):
    return round(float(v), 1)


def sensor_data(world, robot):
    """Lines [ax, ay, az, bx, by, bz, color] and labels [x, y, z, text, color] for one robot's sensors."""
    lines, labels = [], []

    def line(a, b, col):
        lines.append([_r(a[0]), _r(a[1]), _r(a[2]), _r(b[0]), _r(b[1]), _r(b[2]), col])

    for c in robot.components:
        t = c["type"]
        if t == "distance":
            p, d = robot.comp_world(c)
            mx = float(c.get("max_range", 78.0))
            dist = world.raycast(p, d, mx, ignore_robot=robot)
            end = dist if dist is not None else mx
            b = (p[0] + d[0] * end, p[1] + d[1] * end, p[2] + d[2] * end)
            line(p, b, BEAM if dist is not None else BEAM_FAR)
            if dist is not None:                                   # a small cross where it hits
                for ax in ((1.2, 0, 0), (0, 1.2, 0), (0, 0, 1.2)):
                    line((b[0] - ax[0], b[1] - ax[1], b[2] - ax[2]), (b[0] + ax[0], b[1] + ax[1], b[2] + ax[2]),
                         BEAM)
                txt = f"{c['name']}\n{dist:.1f} in ({dist * 2.54:.0f} cm)"
            else:
                txt = f"{c['name']}\nnothing in {mx:.0f} in"
            labels.append([_r(b[0]), _r(b[1]), _r(b[2] + 3), txt, BEAM if dist is not None else BEAM_FAR])
        elif t == "camera":
            v = camera_view(world, robot, c)
            p, f, rr, u = v["pos"], v["f"], v["r"], v["u"]
            far = min(v["range"], 48.0)
            th, tv = math.tan(v["fov"] / 2), math.tan(v["vfov"] / 2)
            corners = []
            for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                corners.append(tuple(p[i] + far * (f[i] + sx * th * rr[i] + sz * tv * u[i]) for i in range(3)))
            for k in range(4):
                line(p, corners[k], CAM)
                line(corners[k], corners[(k + 1) % 4], CAM)
            seen = []
            note = ""
            st = getattr(robot, "cam_frames", {}).get(c["name"])
            if float(c.get("fps", 0) or 0) > 0 and st is not None:     # a real camera the code is using:
                fr = st.get("out")                                      # show the frame the code got
                v = dict(v, tags=fr["tags"] if fr else [])
                if fr:
                    note = f"\nframe {1000 * (world.time - fr['t']):.0f} ms old"
                    if fr["lost"] and fr.get("image"):
                        note += f"\n{fr['lost']} tag(s) in view NOT found in the picture"
                    elif fr["lost"]:
                        note += f", {fr['lost']} tag(s) lost to blur"
            for tg in v["tags"]:
                tp, tn = tg["pos"], tg["normal"]
                line(p, tp, TAG)
                h = G.APRILTAG_SIZE / 2 + 0.4                       # outline around the tag
                # two directions in the tag's own plane (tags under the cells lie flat, facing down)
                side = (1.0, 0.0, 0.0) if abs(tn[0]) < 0.9 else (0.0, 1.0, 0.0)
                d_ = sum(a * b for a, b in zip(side, tn))
                side = tuple(a - d_ * b for a, b in zip(side, tn))
                n_ = math.sqrt(sum(a * a for a in side)) or 1.0
                side = tuple(a / n_ for a in side)
                up = (tn[1] * side[2] - tn[2] * side[1], tn[2] * side[0] - tn[0] * side[2], tn[0] * side[1] - tn[1] * side[0])
                q = [tuple(tp[i] + tn[i] * 0.3 + a * h * side[i] + b * h * up[i] for i in range(3))
                     for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                for k in range(4):
                    line(q[k], q[(k + 1) % 4], TAG)
                labels.append([_r(tp[0]), _r(tp[1]), _r(tp[2] + 4), f"tag {tg['id']}\n{tg['dist'] / 12:.1f} ft", TAG])
                seen.append(str(tg["id"]))
            tip = tuple(p[i] + far * f[i] for i in range(3))
            labels.append([_r(tip[0]), _r(tip[1]), _r(tip[2] + 2),
                           f"{c['name']}: " + (("sees " + ", ".join(seen)) if seen else "no tags") + note,
                           TAG if seen else CAM])
        elif t == "touch":
            p, d = robot.comp_world(c)
            if world.raycast(p, d, 0.8, ignore_robot=robot) is not None:
                labels.append([_r(p[0]), _r(p[1]), _r(p[2] + 3), f"{c['name']}: pressed", TOUCH])
    return lines, labels


# ---------------------------------------------------------------------------------------- code's pose
_NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
_SKIP = re.compile(r"target|error|goal|tag|hive|distance|speed|vel|power|ticks|turn|offset|delta|cam|launch",
                   re.I)
_POSE_WORDS = re.compile(r"robot|pose|pos|position|odo|location|loc|where|field", re.I)


def _unit(caption):
    c = caption.lower()
    if re.search(r"\b(ft|feet|foot)\b", c):
        return 12.0, "ft"
    if re.search(r"\bmm\b", c):
        return 1 / 25.4, "mm"
    if re.search(r"\bcm\b", c):
        return 1 / 2.54, "cm"
    if re.search(r"\b(m|meters?|metres?)\b", c):
        return 39.37, "m"
    return 1.0, "in"


def _ang_unit(caption):
    return 1.0 if re.search(r"\brad", caption, re.I) else math.pi / 180


def parse_pose(lines):
    """Find the robot's own position estimate in its telemetry. Understands lines like
    'Robot X / Y ft: 1.60 / 2.70', 'Pose: 12.0, 30.5, 90' or separate 'Robot X ft' / 'Robot Y ft' /
    'Robot Yaw rad' (or Heading) lines. Units come from the caption (ft, in, cm, mm, m; rad or deg).
    Returns {"x", "y" (inches, in the code's frame), "h" (radians or None), "from"} or None."""
    items = []
    for ln in lines:
        if ":" not in ln:
            continue
        cap, val = ln.split(":", 1)
        nums = [float(v) for v in _NUM.findall(val)]
        if nums:
            items.append((cap.strip(), nums))
    best = None
    # one line with both x and y
    for cap, nums in items:
        if len(nums) >= 2 and re.search(r"\bx\b", cap, re.I) and re.search(r"\by\b", cap, re.I) \
                and not _SKIP.search(cap):
            k, _ = _unit(cap)
            h = None
            if len(nums) >= 3 and re.search(r"\b(h|heading|yaw|theta|angle)\b", cap, re.I):
                h = nums[2] * _ang_unit(cap)
            best = {"x": nums[0] * k, "y": nums[1] * k, "h": h, "from": cap}
            break
    if best is None:
        for cap, nums in items:                                # 'Pose: x, y, h'
            if len(nums) >= 2 and _POSE_WORDS.search(cap) and not _SKIP.search(cap) \
                    and not re.search(r"\b(x|y)\b", cap, re.I):
                k, _ = _unit(cap)
                h = nums[2] * _ang_unit(cap) if len(nums) >= 3 else None
                best = {"x": nums[0] * k, "y": nums[1] * k, "h": h, "from": cap}
                break
    if best is None:                                           # separate X and Y lines
        def pick(axis):
            cands = [(cap, nums) for cap, nums in items
                     if re.search(rf"\b{axis}\b", cap, re.I) and not _SKIP.search(cap)
                     and not re.search(r"\b(x|y)\b.*\b(x|y)\b", cap, re.I)]
            cands.sort(key=lambda cn: 0 if _POSE_WORDS.search(cn[0]) else 1)
            return cands[0] if cands else None
        cx, cy = pick("x"), pick("y")
        if cx and cy:
            best = {"x": cx[1][0] * _unit(cx[0])[0], "y": cy[1][0] * _unit(cy[0])[0], "h": None,
                    "from": f"{cx[0]} + {cy[0]}"}
    if best is None:
        return None
    if best["h"] is None:
        for cap, nums in items:
            if re.search(r"\b(heading|yaw|theta|angle)\b", cap, re.I) and not _SKIP.search(cap):
                best["h"] = nums[0] * _ang_unit(cap)
                best["from"] += f" + {cap}"
                break
    return best


def to_field(x, y, frame):
    """Code-frame inches -> simulator field coordinates (center origin, +x toward the blue wall)."""
    if frame == "A1 corner":          # x from the A (red) wall, y from the 1 (audience) wall
        return x - G.FIELD_HALF, y - G.FIELD_HALF
    return x, y


# ---------------------------------------------------------------------------------------- physics overlays
WHEEL, SLIP, VEL, IMU_C, POWER, SHOT, GRID = 5, 6, 7, 8, 9, 10, 11

# which overlay switch each color belongs to (lines and labels carry only their color)
CATEGORY = {BEAM: "distance", BEAM_FAR: "distance", CAM: "camera", TAG: "tags", TOUCH: "touch",
            WHEEL: "wheels", SLIP: "wheels", VEL: "velocity", IMU_C: "imu", POWER: "power", SHOT: "shot",
            GRID: "grid"}


def _arrow(line, a, b, col, head=2.0):
    line(a, b, col)
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-6:
        return
    ux, uy = dx / n, dy / n
    for s in (+1, -1):
        hx, hy = -ux * head - s * uy * head * 0.6, -uy * head + s * ux * head * 0.6
        line(b, (b[0] + hx, b[1] + hy, b[2]), col)


def physics_data(world, robot):
    """Lines / labels for the drive physics: wheel forces (red = slipping), the robot's speed, the IMU's heading
    against the real one, battery and motor currents, and where a ball would fly right now."""
    lines, labels = [], []

    def line(a, b, col):
        lines.append([_r(a[0]), _r(a[1]), _r(a[2]), _r(b[0]), _r(b[1]), _r(b[2]), col])

    c, s = math.cos(robot.th), math.sin(robot.th)

    def world_pt(fx, lx, z):
        return robot.x + fx * c - lx * s, robot.y + fx * s + lx * c, z

    z = 2.5
    # wheels: force along each wheel's push direction (mecanum pushes at 45 deg), red while it slips
    forces = getattr(robot, "wheel_force_n", {}) or {}
    slip = getattr(robot, "wheel_slip", {}) or {}
    rows = robot.wheel_rows() if hasattr(robot, "wheel_rows") else {}
    spots = {"front_left": (robot.wheelbase / 2, robot.track / 2), "front_right": (robot.wheelbase / 2, -robot.track / 2),
             "back_left": (-robot.wheelbase / 2, robot.track / 2), "back_right": (-robot.wheelbase / 2, -robot.track / 2)}
    for key, f in forces.items():
        if key not in spots or key not in rows:
            continue
        r0, r1 = rows[key][0], rows[key][1]
        n = math.hypot(r0, r1) or 1.0
        L = max(-14.0, min(14.0, f * 0.25))                     # 0.25 in per newton, capped
        fx, lx = spots[key]
        a = world_pt(fx, lx, z)
        b = world_pt(fx + r0 / n * L, lx + r1 / n * L, z)
        col = SLIP if slip.get(key) else WHEEL
        if abs(L) > 0.3:
            _arrow(line, a, b, col, 1.5)
            if slip.get(key):
                labels.append([_r(b[0]), _r(b[1]), _r(z + 3), "slips", SLIP])
    # speed arrow (where the robot is in 0.5 s)
    sp = math.hypot(robot.vx, robot.vy)
    if sp > 1.0:
        a = (robot.x, robot.y, z + 1)
        b = (robot.x + robot.vx * 0.5, robot.y + robot.vy * 0.5, z + 1)
        _arrow(line, a, b, VEL, 2.5)
        labels.append([_r(b[0]), _r(b[1]), _r(z + 4), f"{sp:.0f} in/s" + (f", {math.degrees(robot.w):+.0f} deg/s"
                                                                          if abs(robot.w) > 0.05 else ""), VEL])
    # IMU heading against the real heading
    if hasattr(robot, "imu_th0"):
        ih = robot.imu_th0 + robot.imu_yaw
        h = max(robot.hl, 8.0) + 6.0
        zz = float(getattr(robot, "height", 14)) + 2.0
        line((robot.x, robot.y, zz), (robot.x + math.cos(robot.th) * h, robot.y + math.sin(robot.th) * h, zz), IMU_C)
        tip = (robot.x + math.cos(ih) * h, robot.y + math.sin(ih) * h, zz)
        _arrow(line, (robot.x, robot.y, zz), tip, IMU_C, 2.0)
        err = math.degrees((ih - robot.th + math.pi) % (2 * math.pi) - math.pi)
        labels.append([_r(tip[0]), _r(tip[1]), _r(zz + 3), f"IMU off by {err:+.1f} deg", IMU_C])
    # battery and motor currents
    amps = [(n, m.current) for n, m in robot.motors.items() if abs(getattr(m, "current", 0.0)) >= 0.3]
    txt = f"battery {getattr(robot, 'v_batt', 12.8):.2f} V"
    if amps:
        txt += "\n" + "\n".join(f"{n} {a:.1f} A" for n, a in sorted(amps, key=lambda q: -q[1])[:6])
    labels.append([_r(robot.x), _r(robot.y), _r(float(getattr(robot, "height", 14)) + 14), txt, POWER])
    # where a ball leaves the launcher right now and where it goes
    for comp in robot.components:
        if comp["type"] != "launcher":
            continue
        ratio = robot.flywheel_ratio(comp)
        if ratio < 0.1:
            continue
        from . import shot_tuner
        p, yaw, pitch = shot_tuner.launch_from(robot, comp)
        speed = float(comp.get("max_speed", 300)) * ratio
        pts, _ = _flight(world, robot, p, yaw, pitch, speed)
        res = shot_tuner.fly(world, robot, G.POLLEN, p, yaw, pitch, speed, robot.vx, robot.vy)["how"]
        for k in range(len(pts) - 1):
            line(pts[k], pts[k + 1], SHOT)
        e = pts[-1]
        labels.append([_r(e[0]), _r(e[1]), _r(e[2] + 4), f"shot at {ratio * 100:.0f} % speed: {res}", SHOT])
    return lines, labels


def _flight(world, robot, p, yaw, pitch, speed, t_max=2.5):
    """Points of a ball's flight (gravity + air drag, like the simulator) and how it ends."""
    from .world import GRAVITY
    dt = 1.0 / 60.0
    k = G.drag_k(G.POLLEN)
    x, y, zz = p
    v = [math.cos(pitch) * math.cos(yaw) * speed + robot.vx, math.cos(pitch) * math.sin(yaw) * speed + robot.vy,
         math.sin(pitch) * speed]
    pts, t = [(x, y, zz)], 0.0
    h = world.hives.get(robot.alliance)
    while t < t_max:
        v[2] -= GRAVITY * dt
        x, y, zz = x + v[0] * dt, y + v[1] * dt, zz + v[2] * dt
        s = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
        f = max(0.0, 1.0 - k * s * dt)
        v = [v[0] * f, v[1] * f, v[2] * f]
        t += dt
        pts.append((x, y, zz))
        if zz < G.POLLEN_R:
            return pts, "lands"
        if abs(x) > G.FIELD_HALF or abs(y) > G.FIELD_HALF:
            return pts, "hits the wall"
        if h is not None and zz > 25:
            for hh in world.hives.values():
                lx, ly, lz = hh.to_local(x, y, zz)
                for sd in (+1, -1):
                    a0, a1, b0, b1, c0, c1 = hh.cell_box(sd)
                    if a0 < lx < a1 and b0 < ly < b1 and c0 < lz < c1:
                        return pts, ("into the up cell" if hh is h and sd == hh.up_side else "hits a HIVE")
    return pts, "still flying"


def grid_data():
    """Tile lines and names (A1 .. F6: columns A-F from the red wall, rows 1-6 from the audience wall)."""
    lines, labels = [], []
    hf = G.FIELD_HALF
    for i in range(7):
        v = -hf + i * 24.0
        lines.append([v, -hf, 0.25, v, hf, 0.25, GRID])
        lines.append([-hf, v, 0.25, hf, v, 0.25, GRID])
    for ci, col in enumerate("ABCDEF"):
        for ri in range(6):
            labels.append([-hf + 12 + ci * 24, -hf + 12 + ri * 24, 1.0, f"{col}{ri + 1}", GRID])
    return lines, labels
