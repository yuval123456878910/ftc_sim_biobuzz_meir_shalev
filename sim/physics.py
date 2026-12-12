"""Small 2D/3D collision helpers (no engine needed, pure math)."""
import math


def rot(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return x * c - y * s, x * s + y * c


def obb_corners(x, y, th, hl, hw):
    """Corners of an oriented box. hl = half length (along heading), hw = half width."""
    out = []
    for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        dx, dy = rot(sx * hl, sy * hw, th)
        out.append((x + dx, y + dy))
    return out


def to_local(px, py, x, y, th):
    return rot(px - x, py - y, -th)


def obb_circle_push(x, y, th, hl, hw, cx, cy, r):
    """If circle (cx,cy,r) overlaps the box, return (nx, ny, depth): the direction to push the
    BOX (world frame, unit) and how far. Otherwise None."""
    lx, ly = to_local(cx, cy, x, y, th)
    qx = max(-hl, min(hl, lx))
    qy = max(-hw, min(hw, ly))
    dx, dy = lx - qx, ly - qy
    d2 = dx * dx + dy * dy
    if d2 > r * r:
        return None
    if d2 > 1e-9:
        d = math.sqrt(d2)
        nx, ny = dx / d, dy / d
        depth = r - d
    else:  # center inside the box: push along the smallest axis
        px_, py_ = hl - abs(lx), hw - abs(ly)
        if px_ < py_:
            nx, ny, depth = (1.0 if lx > 0 else -1.0), 0.0, px_ + r
        else:
            nx, ny, depth = 0.0, (1.0 if ly > 0 else -1.0), py_ + r
    wx, wy = rot(nx, ny, th)
    # box must move opposite to the circle direction
    return -wx, -wy, depth


def _project(corners, ax, ay):
    vals = [cx * ax + cy * ay for cx, cy in corners]
    return min(vals), max(vals)


def sat(corners_a, corners_b):
    """Separating axis test for two convex quads. Returns (nx, ny, depth) to push A out of B, or None."""
    best = None
    for poly in (corners_a, corners_b):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            ax, ay = -(y2 - y1), x2 - x1
            n = math.hypot(ax, ay)
            if n < 1e-9:
                continue
            ax, ay = ax / n, ay / n
            a0, a1 = _project(corners_a, ax, ay)
            b0, b1 = _project(corners_b, ax, ay)
            overlap = min(a1, b1) - max(a0, b0)
            if overlap <= 0:
                return None
            if best is None or overlap < best[2]:
                ca = sum(c[0] * ax + c[1] * ay for c in corners_a) / 4
                cb = sum(c[0] * ax + c[1] * ay for c in corners_b) / 4
                sgn = 1.0 if ca >= cb else -1.0
                best = (ax * sgn, ay * sgn, overlap)
    return best


def rect_corners(rect):
    x0, x1, y0, y1 = rect
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def quad_overlaps_rect(corners, rect):
    return sat(corners, rect_corners(rect)) is not None


def ray_obb_2d(ox, oy, dx, dy, x, y, th, hl, hw):
    """Distance along a 2D ray (unit dir) to an oriented box, or None."""
    lox, loy = to_local(ox, oy, x, y, th)
    ldx, ldy = rot(dx, dy, -th)
    tmin, tmax = -1e9, 1e9
    for o, d, h in ((lox, ldx, hl), (loy, ldy, hw)):
        if abs(d) < 1e-12:
            if o < -h or o > h:
                return None
        else:
            t1, t2 = (-h - o) / d, (h - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
            if tmin > tmax:
                return None
    if tmax < 0:
        return None
    return max(tmin, 0.0)


def ray_circle_2d(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    s = math.sqrt(disc)
    t = -b - s
    if t < 0:
        t = -b + s
    return t if t >= 0 else None


def ray_sphere(o, d, c, r):
    fx, fy, fz = o[0] - c[0], o[1] - c[1], o[2] - c[2]
    b = fx * d[0] + fy * d[1] + fz * d[2]
    cc = fx * fx + fy * fy + fz * fz - r * r
    disc = b * b - cc
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else None


def rot_x(y, z, a):
    """Rotate (y, z) about the x axis by angle a."""
    c, s = math.cos(a), math.sin(a)
    return y * c - z * s, y * s + z * c
