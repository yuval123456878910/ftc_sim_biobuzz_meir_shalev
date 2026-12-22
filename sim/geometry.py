"""BIOBUZZ field geometry, taken from the 2026-2027 Competition Manual (TU13), section 9.

Coordinate system (FTC style, all lengths in INCHES):
  * origin = center of the field, on the tiles
  * +x  -> toward the BLUE alliance area (right side when looking from the audience)
  * +y  -> away from the audience (toward the rear wall)
  * +z  -> up
  * heading 0 = facing +x, counter-clockwise positive (degrees in the UI, radians inside)
Red alliance area is on the left (-x), blue on the right (+x).
"""
import math

# ---------------------------------------------------------------- field
FIELD_HALF = 72.0            # 144 in x 144 in inside the walls
TILE = 24.0
WALL_HEIGHT = 12.0           # perimeter wall height (approx.)
WALL_THICKNESS = 1.0

# ---------------------------------------------------------------- scoring elements
POLLEN_R = 2.8 / 2           # yellow, 2.8 in balls
NECTAR_R = 3.6 / 2           # red / blue, 3.6 in balls
POLLEN, RED_NECTAR, BLUE_NECTAR = 0, 1, 2
KIND_NAMES = {POLLEN: "pollen", RED_NECTAR: "red nectar", BLUE_NECTAR: "blue nectar"}
KIND_RADIUS = {POLLEN: POLLEN_R, RED_NECTAR: NECTAR_R, BLUE_NECTAR: NECTAR_R}
# Air drag: deceleration = DRAG_K * speed^2 (per inch), DRAG_K = 0.5 * air density * Cd * area / mass.
# The manual gives no ball mass: these assume light plastic balls (pollen ~10 g, nectar ~20 g, Cd 0.47).
# Raise the mass (lower DRAG_K) for heavier balls, set 0 to turn drag off.
AIR_DENSITY = 1.2            # kg/m^3
BALL_CD = 0.47               # drag coefficient of a sphere
KIND_MASS_KG = {POLLEN: 0.010, RED_NECTAR: 0.020, BLUE_NECTAR: 0.020}


def drag_k(kind):
    """Quadratic drag constant in 1/inch for a ball kind."""
    import math as _m
    r_m = KIND_RADIUS[kind] * 0.0254
    return 0.5 * AIR_DENSITY * BALL_CD * _m.pi * r_m * r_m / KIND_MASS_KG[kind] * 0.0254

# ---------------------------------------------------------------- HIVE structure (9.6)
FRAME_HALF_X = 49.46 / 2     # frame width (x)
FRAME_HALF_Y = 38.95 / 2     # frame depth at its base (y)
FRAME_LEG_X = FRAME_HALF_X - 0.5
FRAME_BAR_H = 2.0            # solid bar on the floor joining the two feet of each A-frame (height read off the drawing):
                             # robots pass under the HIVES along y (audience <-> back), never through an A-frame along x
FRAME_BARS = [(s * FRAME_LEG_X - 0.5, s * FRAME_LEG_X + 0.5, -FRAME_HALF_Y, FRAME_HALF_Y) for s in (-1, 1)]   # x0, x1, y0, y1
PIVOT_Z = 43.95              # pivot axis height above the tiles
HIVE_X = {"red": -25.5 / 2, "blue": 25.5 / 2}   # hive center-to-center 25.5 in
HIVE_TILT_DEG = 30.0         # each HIVE rests tilted +-30 deg
HIVE_ARM_HALF = 42.91 / 2    # overall hive length 42.91 in
CELL_LEN = 12.04             # cell length along the arm
CELL_GAP_HALF = 18.84 / 2    # gap between the two cells
CELL_WIDTH = 20.0            # cell opening 20 in wide ...
CELL_HEIGHT = 14.0           # ... by 14 in tall
CELL_AXIS_UP = 5.6           # cell axis sits this far above the pivot (fits "bottom of opening 53.5 in")
# How heavy the upward cell must get before the hive tips (pollen = 1, nectar = 2).
# The manual only says "enough" - tune it here.  3 staged nectar = 6.
HIVE_TIP_WEIGHT = 10.0
KIND_WEIGHT = {POLLEN: 1.0, RED_NECTAR: 2.0, BLUE_NECTAR: 2.0}
HIVE_TIP_TIME = 0.6          # seconds the tipping animation takes

# AprilTag ids under each cell (9.9). side +1 = rear (away from audience), -1 = audience side
APRILTAG_IDS = {("red", +1): [30, 31, 32, 33], ("red", -1): [34, 35, 36, 37],
                ("blue", -1): [38, 39, 40, 41], ("blue", +1): [42, 43, 44, 45]}
APRILTAG_SIZE = 3.25         # the black square of the tag (the code is 8x8 cells, plus a white margin)
TAG_BELOW_CELL = 0.36        # tags sit just under the cell floor, facing down
APRILTAG_X = (-6.5, -2.75, 2.75, 6.5)   # tag centers left / right of the middle of the cell (figure 9-15)


def hive_tags(alliance, side):
    """[(id, x from the middle of the cell)] of the 4 tags under a cell. Each cluster's bottom edge is toward the
    middle of the field, so seen from the audience the far ones run the other way: 33 32 31 30 (figure 9-17)."""
    return [(tid, x if side < 0 else -x) for tid, x in zip(APRILTAG_IDS[(alliance, side)], APRILTAG_X)]


def tag_up(tid, n):
    """Which way the top edge of a tag points (unit vector); n = the way its face looks. Under a cell (facing down):
    away from the middle of the field. Any other tag (Test bench): up."""
    side = next((s for (_, s), ids in APRILTAG_IDS.items() if tid in ids), 0)
    want = (0.0, float(side), 0.0) if side and n[2] < -0.8 else (0.0, 0.0, 1.0)
    k = sum(a * b for a, b in zip(want, n))
    u = [a - k * b for a, b in zip(want, n)]
    d = math.sqrt(sum(a * a for a in u))
    return tuple(a / d for a in u) if d > 1e-6 else (0.0, 1.0, 0.0)

# ---------------------------------------------------------------- FLOWERS (9.7)
FLOWER_TOP_Z = 21.5          # top opening height
FLOWER_OPEN_R = 2.0          # 4 in top opening
FLOWER_TUBE_R = 2.4          # outside radius used for collisions
FLOWER_MID_Z = 4.0           # middle ring: bottom of the scoring volume (retrieval opening 3.55 + ring)
FLOWER_WALL_OFFSET = 3.2     # flower center distance from the wall
_F = FIELD_HALF - FLOWER_WALL_OFFSET
# four flowers on the walls, rotationally symmetric (Figure 9-2 / 10-2)
FLOWERS = [(-24.0, _F), (_F, 24.0), (24.0, -_F), (-_F, -24.0)]

# ---------------------------------------------------------------- zones (9.3)
# rectangles as (xmin, xmax, ymin, ymax)
LOADING_ZONE = {"red": (-72.0, -72.0 + 11.0, 24.0, 47.0),
                "blue": (72.0 - 11.0, 72.0, -47.0, -24.0)}
GARDEN = {"red": (-72.0, -72.0 + 23.0, -72.0, -70.0),
          "blue": (72.0 - 23.0, 72.0, 70.0, 72.0)}
# alliance area outside the field (for staging the 5 NECTAR)
ALLIANCE_AREA = {"red": (-72.0 - 54.0, -72.0, -48.5, 48.5),
                 "blue": (72.0, 72.0 + 54.0, -48.5, 48.5)}
ALLIANCE_NECTAR_SPOT = {"red": (-78.0, 0.0), "blue": (78.0, 0.0)}

# ---------------------------------------------------------------- match timing (10.4)
AUTO_TIME = 30.0
TRANSITION_TIME = 8.0
TELEOP_TIME = 120.0
ENDGAME_TIME = 60.0          # FLOWER scoring and all nectar open with 60 s left

# ---------------------------------------------------------------- points (Table 10-2)
PTS_LEAVE = 3
PTS_PARK = 5
PTS_TIP = 20
PTS_CELL = 2
PTS_BOTTOM_NECTAR = 5
PTS_FLOWER_OWNED = 2
PTS_GARDEN = 1
PTS_MINOR_FOUL = 5            # credited to the opponent (11.2)
PTS_MAJOR_FOUL = 20

# default start poses (touching the wall, own side, outside the loading zone)
DEFAULT_START = {"red": (-72.0 + 9.0, 10.0, 0.0), "blue": (72.0 - 9.0, -10.0, 180.0)}


def hive_leg_points(h):
    """(x, y) of the four frame legs at height h (legs lean in to the pivot)."""
    k = max(0.0, 1.0 - h / PIVOT_Z)
    pts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            pts.append((sx * FRAME_LEG_X, sy * FRAME_HALF_Y * k))
    return pts


def rect_contains(rect, x, y, margin=0.0):
    x0, x1, y0, y1 = rect
    return x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
