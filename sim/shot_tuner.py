"""Shot tuner: which flywheel speeds score from a spot, using the same physics as the simulator
(gravity, quadratic air drag, a ball only scores when it comes in through the up cell's opening).

    best = scan(world, robot, launcher)          # speeds that score from where the robot stands
    rows = table(world, robot, launcher)         # distance -> ticks/s, for the team's aiming code
"""
import math

from . import geometry as G
from .world import GRAVITY

DT = 1.0 / 120.0             # same step as the simulator, so "came through the opening" matches


def target_hive(world, robot):
    return world.hives[robot.alliance]


def opening_center(world, robot):
    h = target_hive(world, robot)
    return h.to_world(0.0, h.up_side * G.HIVE_ARM_HALF, G.CELL_AXIS_UP)


def motor_max_tps(robot, comp):
    m = robot.motors.get(comp.get("motor", ""))
    return m.max_tps if m else None


def speed_for_tps(robot, comp, tps):
    """Ball exit speed (in/s) at a flywheel speed, like the simulator's launcher."""
    mx = motor_max_tps(robot, comp)
    ratio = 1.0 if not mx else max(0.0, min(1.0, tps / mx))
    return float(comp.get("max_speed", 300)) * ratio


def launch_from(robot, comp, x=None, y=None, th=None):
    """Launch point and yaw/pitch for the robot at (x, y, th) (default: where it is now)."""
    ox, oy, oth = robot.x, robot.y, robot.th
    if x is not None:
        robot.x, robot.y = x, y
    if th is not None:
        robot.th = th
    try:
        p, _ = robot.comp_world(comp)
        yaw = robot.th + math.radians(comp.get("yaw", 0.0))
        pitch = robot.launcher_pitch(comp)
    finally:
        robot.x, robot.y, robot.th = ox, oy, oth
    return p, yaw, pitch


def aim_heading(world, robot, comp, x=None, y=None):
    """Robot heading that points the launcher at the opening center (a few passes, since the
    launcher may sit off the robot's center)."""
    x = robot.x if x is None else x
    y = robot.y if y is None else y
    tx, ty, _ = opening_center(world, robot)
    th = math.atan2(ty - y, tx - x) - math.radians(comp.get("yaw", 0.0))
    for _ in range(4):
        (lx, ly, _), yaw, _ = launch_from(robot, comp, x, y, th)
        th += G.wrap_angle(math.atan2(ty - ly, tx - lx) - yaw)
    return G.wrap_angle(th)


def fly(world, robot, kind, p, yaw, pitch, speed, vx=0.0, vy=0.0, t_max=3.0):
    """Follow one ball. Returns a dict: scored, how (text), dz / dx at the opening plane (in)."""
    h = target_hive(world, robot)
    side = h.up_side
    rb = G.KIND_RADIUS[kind]
    k = G.drag_k(kind)
    x, y, z = p
    v = [math.cos(pitch) * math.cos(yaw) * speed + vx, math.cos(pitch) * math.sin(yaw) * speed + vy,
         math.sin(pitch) * speed]
    x0, x1, y0, y1, z0, z1 = h.cell_box(side)
    plane = side * G.HIVE_ARM_HALF
    cross = None
    best_d = 1e9
    t = 0.0
    while t < t_max:
        prev = (x, y, z)
        v[2] -= GRAVITY * DT
        x, y, z = x + v[0] * DT, y + v[1] * DT, z + v[2] * DT
        s = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
        f = max(0.0, 1.0 - k * s * DT)
        v = [v[0] * f, v[1] * f, v[2] * f]
        t += DT
        if z < rb or abs(x) > G.FIELD_HALF or abs(y) > G.FIELD_HALF:
            break
        lx, ly, lz = h.to_local(x, y, z)
        plx, ply, plz = h.to_local(*prev)
        # crossing the opening plane, moving in
        if cross is None and side * ply >= side * plane >= side * ly:
            a = (side * ply - side * plane) / max(1e-9, side * ply - side * ly)
            cx, cz = plx + (lx - plx) * a, plz + (lz - plz) * a
            cross = (cx, cz)
        best_d = min(best_d, math.dist((lx, ly, lz), (0.0, plane, G.CELL_AXIS_UP)))
        if z > 25:
            for hh in world.hives.values():
                hx, hy, hz = hh.to_local(x, y, z)
                for sd in (+1, -1):
                    a0, a1, b0, b1, c0, c1 = hh.cell_box(sd)
                    if a0 < hx < a1 and b0 < hy < b1 and c0 < hz < c1:
                        qx, qy, qz = hh.to_local(*prev)
                        through = sd * qy >= G.HIVE_ARM_HALF - 1.0
                        if hh is h and sd == side and through:
                            return {"scored": True, "how": "SCORES", "dz": 0.0, "dx": 0.0, "t": t}
                        return _miss(cross, x0, x1, z0, z1, "hits the HIVE")
    return _miss(cross, x0, x1, z0, z1, None)


def _miss(cross, x0, x1, z0, z1, hit):
    if cross is None:
        return {"scored": False, "how": hit or "falls SHORT (never reaches the opening)", "dz": None, "dx": None}
    cx, cz = cross
    dz = 0.0 if z0 <= cz <= z1 else (cz - z1 if cz > z1 else cz - z0)
    dx = 0.0 if x0 <= cx <= x1 else (cx - x1 if cx > x1 else cx - x0)
    parts = []
    if dz:
        parts.append(f"{abs(dz):.0f} in too {'HIGH' if dz > 0 else 'LOW'}")
    if dx:
        parts.append(f"{abs(dx):.0f} in to the side")
    return {"scored": False, "how": hit or (", ".join(parts) if parts else "hits the opening's edge"),
            "dz": dz, "dx": dx}


def scan(world, robot, comp, aim=True, x=None, y=None, kind=G.POLLEN, step=10.0):
    """Try every flywheel speed (step ticks/s) from (x, y). Returns a summary dict."""
    x = robot.x if x is None else x
    y = robot.y if y is None else y
    th = aim_heading(world, robot, comp, x, y) if aim else robot.th
    p, yaw, pitch = launch_from(robot, comp, x, y, th)
    mx = motor_max_tps(robot, comp) or 2800.0
    tx, ty, tz = opening_center(world, robot)
    out = {"x": x, "y": y, "heading_deg": math.degrees(th), "pitch_deg": math.degrees(pitch),
           "launch_z": p[2], "dist_ft": math.hypot(tx - x, ty - y) / 12.0,
           "launcher_dist_ft": math.hypot(tx - p[0], ty - p[1]) / 12.0, "max_tps": mx, "hits": [], "tries": []}
    tps = step
    while tps <= mx + 1e-6:
        r = fly(world, robot, kind, p, yaw, pitch, speed_for_tps(robot, comp, tps))
        out["tries"].append((tps, r))
        if r["scored"]:
            out["hits"].append(tps)
        tps += step
    if out["hits"]:
        # the middle of the longest run of scoring speeds = the most forgiving speed
        runs, cur = [], [out["hits"][0]]
        for a in out["hits"][1:]:
            if a - cur[-1] <= step + 1e-6:
                cur.append(a)
            else:
                runs.append(cur)
                cur = [a]
        runs.append(cur)
        run = max(runs, key=len)
        out["lo"], out["hi"] = run[0], run[-1]
        out["best"] = round((run[0] + run[-1]) / 2 / 5) * 5
    else:
        out["lo"] = out["hi"] = out["best"] = None
        # what goes wrong at full speed, and at a medium speed
        out["why"] = out["tries"][-1][1]["how"] if out["tries"] else "no launcher speed"
    return out


def tps_text(s):
    if s["best"] is None:
        return f"No speed scores from here (at full speed it {s['why']})."
    return f"Scores at {s['lo']:.0f}-{s['hi']:.0f} ticks/s, best {s['best']:.0f} ticks/s"


def table(world, robot, comp, d_from=1.5, d_to=10.0, d_step=0.25, kind=G.POLLEN):
    """Distance (ft, robot center to the opening center, flat) -> ticks/s, along the line from the
    opening through the robot's current spot when it stands in front of the open cell, else straight
    out from the opening. Spots off the field or under the HIVE are skipped."""
    tx, ty, _ = opening_center(world, robot)
    h = target_hive(world, robot)
    out_ang = math.pi / 2 if h.up_side > 0 else -math.pi / 2       # straight out of the open cell
    ang = math.atan2(robot.y - ty, robot.x - tx)
    # use the robot's direction only when it stands in front of the opening (within 60 deg)
    if math.hypot(robot.x - tx, robot.y - ty) < 12 or abs(G.wrap_angle(ang - out_ang)) > math.radians(60):
        ang = out_ang
    rows = []
    reach = math.hypot(robot.hl, robot.hw)
    d = d_from
    while d <= d_to + 1e-6:
        x, y = tx + math.cos(ang) * d * 12, ty + math.sin(ang) * d * 12
        inside = abs(x) > G.FIELD_HALF - reach * 0.7 or abs(y) > G.FIELD_HALF - reach * 0.7
        under = abs(y) < G.HIVE_ARM_HALF + reach * 0.5 and abs(x - h.cx) < G.CELL_WIDTH / 2 + reach * 0.5
        if not inside and not under:
            s = scan(world, robot, comp, True, x, y, kind)
            rows.append((round(d, 2), s))
        d += d_step
    return rows, math.degrees(ang)


def table_text(rows, comp, robot_name):
    """Plain text + a Java array to paste into the aiming code."""
    lines = [f"# Shot table for {robot_name}: launcher '{comp.get('name')}' at "
             f"{comp.get('pitch')} deg; distance = robot center to the HIVE opening center (flat), ft",
             "# distance_ft  lowest_tps  best_tps  highest_tps"]
    good = []
    for d, s in rows:
        if s["best"] is None:
            lines.append(f"{d:5.2f}   -  no speed scores ({s['why']})")
        else:
            lines.append(f"{d:5.2f}   {s['lo']:6.0f}  {s['best']:6.0f}  {s['hi']:6.0f}")
            good.append((d, s["best"]))
    if good:
        lines.append("")
        lines.append("// Java: distance (ft) -> flywheel ticks/s; interpolate between rows")
        lines.append("static final double[][] SHOT_TABLE = {")
        lines.extend(f"    {{{d:.2f}, {t:.0f}}}," for d, t in good)
        lines.append("};")
    return "\n".join(lines)
