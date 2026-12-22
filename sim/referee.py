"""Automatic referee: the BIOBUZZ penalties (manual section 11.4) that the simulator can detect.

A foul credits points to the OTHER alliance: MINOR FOUL = 5, MAJOR FOUL = 20 (section 11.2).
Rules that the manual only penalizes "if STRATEGIC" give a VERBAL WARNING first and a foul when the
behaviour matches the manual's examples of STRATEGIC play (e.g. ramming the HIVE at high speed,
holding 6+ balls, or doing it again and again).

Detected:
  G402  AUTO: no opponent interference (balls or robots on the opponent's half)   MAJOR per match
  G403  no powered movement in the AUTO-TELEOP transition                         WARNING
  G407  control no more than 4 balls                                              WARNING / MAJOR + YELLOW CARD
  G408  don't control opponent NECTAR                                             WARNING / YELLOW CARD
  G410  NECTAR into a FLOWER only in the last 60 s                                MAJOR per NECTAR
  G417  don't meddle with the HIVE (ramming its frame)                            WARNING / MAJOR + YELLOW CARD
  G421  3-count on PINS                                                           MAJOR + MAJOR every 3 s

Outside a match (Sandbox) the same checks run, but nothing is scored: you see what a referee would call.
"""
import math

from . import geometry as G
from .physics import obb_circle_push, rect_corners, sat

MINOR, MAJOR = G.PTS_MINOR_FOUL, G.PTS_MAJOR_FOUL
RAM_SPEED = 30.0          # in/s: hitting the HIVE frame faster than this counts as ramming (G417 A)
PIN_TIME = 3.0            # s (G421)
OPP_NECTAR = {"red": G.BLUE_NECTAR, "blue": G.RED_NECTAR}

RULES = {
    "G402": "No AUTO opponent interference",
    "G403": "ROBOTS are motionless between AUTO and TELEOP",
    "G407": "No more than 4 SCORING ELEMENTS at a time",
    "G408": "Don't CONTROL opponent NECTAR",
    "G410": "NECTAR only goes into FLOWERS with one minute left",
    "G417": "ROBOTS may not meddle with the HIVE structure",
    "G421": "There is a 3-count on PINS",
}


def _opp(al):
    return "blue" if al == "red" else "red"


class Referee:
    def __init__(self, world, match=None):
        self.world = world
        self.match = match
        self.reset()

    def reset(self):
        self.fouls = []                 # dicts: t, rule, level, points, alliance (offender), robot, text, scored
        self._once = set()              # (rule, robot id, tag) already called this match
        self._count = {}                # (rule, robot id) -> instances
        self._over4 = {}                # robot id -> in a >4 episode
        self._opp_nectar = {}           # robot id -> set of opponent nectar balls held
        self._hive_hits = {}            # robot id -> [times of separate HIVE contacts]
        self._hive_last = {}            # robot id -> last HIVE contact time
        self._static_t = {}             # robot id -> last time it was pushed by a wall / field element
        self._pins = {}                 # (pinner id, pinned id) -> dict(start, last, called)

    # ------------------------------------------------------------------ helpers
    @property
    def in_match(self):
        return self.match is not None and self.match.running

    def _phase(self):
        return self.match.phase if self.in_match else "sandbox"

    def points_for(self, alliance):
        """Penalty points credited TO this alliance (fouls of the other alliance)."""
        return sum(f["points"] for f in self.fouls if f["scored"] and f["alliance"] != alliance)

    def _call(self, robot, rule, level, text, points=0):
        scored = self.in_match and points > 0
        f = {"t": round(self.world.time, 2), "phase": self._phase(), "rule": rule, "title": RULES.get(rule, ""),
             "level": level, "points": points if self.in_match else 0, "would_be_points": points,
             "alliance": robot.alliance, "robot": robot.cfg.get("name", "robot"), "dummy": robot.dummy,
             "text": text, "scored": scored}
        self.fouls.append(f)
        if self.in_match:
            tail = f" (+{points} {_opp(robot.alliance).upper()})" if points else ""
        else:
            tail = f" (sandbox: would be +{points} {_opp(robot.alliance).upper()})" if points else " (sandbox)"
        short = level.replace(" FOUL", "").replace(" + YELLOW CARD", " + YELLOW").replace("VERBAL ", "")
        self.world.log(f"{robot.alliance.upper()} {short} {rule}: {text}{tail}")
        rec = getattr(self.world, "recorder", None)
        if rec is not None and hasattr(rec, "on_foul"):
            rec.on_foul(self.world, f)
        return f

    def _first(self, key):
        if key in self._once:
            return False
        self._once.add(key)
        return True

    def _near_field(self, r, margin=1.5):
        """Is the robot up against a wall, a FLOWER or a HIVE leg (so it can't back away)?"""
        lim = G.FIELD_HALF - margin
        if any(abs(cx) > lim or abs(cy) > lim for cx, cy in r.corners()):
            return True
        return any(obb_circle_push(r.x, r.y, r.th, r.hl, r.hw, cx, cy, cr + margin)
                   for cx, cy, cr in self.world.static_circles(r.height)) or \
            any(sat(r.corners(), rect_corners((x0 - margin, x1 + margin, y0 - margin, y1 + margin))) for x0, x1, y0, y1 in G.FRAME_BARS)

    def _side_of(self, x):
        return "red" if x < 0 else "blue"     # columns A-C = red half, D-F = blue half (G402)

    # ------------------------------------------------------------------ hooks from the world
    def on_intake(self, robot, b):
        w = self.world
        if self._phase() == "auto" and not robot.dummy:
            x = float(w.pos[b][0])
            if self._side_of(x) != robot.alliance and self._first(("G402", robot.id, "ball")):
                self._call(robot, "G402", "MAJOR FOUL",
                           f"took a ball from the opponent's half during AUTO (x = {x:.0f} in)", MAJOR)

    def on_flower(self, b):
        """A ball entered a FLOWER through its top."""
        w = self.world
        if int(w.kind[b]) == G.POLLEN or not self.in_match:
            return
        rid = int(w.owner_robot[b])
        robot = next((r for r in w.robots if r.id == rid), None)
        if robot is None:
            return
        m = self.match
        early = m.phase in ("auto", "transition") or (m.phase == "teleop" and not m.endgame())
        if early:
            left = m.time_left() + (G.TELEOP_TIME if m.phase != "teleop" else 0)
            self._call(robot, "G410", "MAJOR FOUL",
                       f"put NECTAR into a FLOWER with {left:.0f} s left in the period (only allowed in the last 60 s)",
                       MAJOR)

    def on_static_contact(self, robot, what, speed):
        now = self.world.time
        self._static_t[robot.id] = now
        if what != "a HIVE leg" or robot.dummy:
            return
        last = self._hive_last.get(robot.id, -9)
        self._hive_last[robot.id] = now
        if now - last < 0.4:
            return                                  # same bump
        hits = [t for t in self._hive_hits.get(robot.id, []) if now - t < 10.0] + [now]
        self._hive_hits[robot.id] = hits
        if speed > RAM_SPEED and self._first(("G417", robot.id, "major")):
            self._call(robot, "G417", "MAJOR FOUL + YELLOW CARD",
                       f"rammed the HIVE frame at {speed:.0f} in/s", MAJOR)
        elif len(hits) >= 3 and self._first(("G417", robot.id, "major")):
            self._call(robot, "G417", "MAJOR FOUL + YELLOW CARD",
                       f"hit the HIVE frame {len(hits)} times in 10 s", MAJOR)
        elif self._first(("G417", robot.id, "warn")):
            self._call(robot, "G417", "VERBAL WARNING", f"bumped the HIVE frame ({speed:.0f} in/s)")

    def on_robot_contact(self, a, b):
        now = self.world.time
        if a.alliance == b.alliance:
            return
        # G402: contact while on the opponent's half during AUTO
        if self._phase() == "auto":
            for r in (a, b):
                if not r.dummy and self._side_of(r.x) != r.alliance and self._first(("G402", r.id, "robot")):
                    self._call(r, "G402", "MAJOR FOUL",
                               "touched an opponent robot on the opponent's half during AUTO", MAJOR)
        # G421: a driving robot pressing an opponent against the field
        for pinner, pinned in ((a, b), (b, a)):
            if pinner.dummy:
                continue
            key = (pinner.id, pinned.id)
            p = self._pins.get(key)
            if p is None or now - p["last"] > 1.0:
                p = {"start": now, "last": now, "called": 0, "against": 0.0}
                self._pins[key] = p
            p["last"] = now

    # ------------------------------------------------------------------ every step
    def step(self, dt):
        w = self.world
        now = w.time
        phase = self._phase()
        if self.in_match and phase not in ("auto", "transition", "teleop"):
            return
        for r in w.robots:
            if r.dummy:
                continue
            # G407: more than 4 balls
            n = len(r.stored)
            if n >= 5:
                if not self._over4.get(r.id):
                    self._over4[r.id] = True
                    k = self._count[("G407", r.id)] = self._count.get(("G407", r.id), 0) + 1
                    if (n >= 6 or k >= 3) and self._first(("G407", r.id, "major")):
                        self._call(r, "G407", "MAJOR FOUL + YELLOW CARD",
                                   f"is holding {n} balls" + (f" (time #{k})" if k > 1 else ""), MAJOR)
                    elif self._first(("G407", r.id, "warn")):
                        self._call(r, "G407", "VERBAL WARNING", f"is holding {n} balls (max 4)")
                elif n >= 6 and self._first(("G407", r.id, "major")):
                    self._call(r, "G407", "MAJOR FOUL + YELLOW CARD", f"is holding {n} balls", MAJOR)
            else:
                self._over4[r.id] = False
            # G408: opponent nectar
            held = {b for b in r.stored if int(w.kind[b]) == OPP_NECTAR[r.alliance]}
            new = held - self._opp_nectar.get(r.id, set())
            self._opp_nectar[r.id] = held
            for _ in new:
                k = self._count[("G408", r.id)] = self._count.get(("G408", r.id), 0) + 1
                if k >= 3 and self._first(("G408", r.id, "card")):
                    self._call(r, "G408", "YELLOW CARD", f"picked up opponent NECTAR again (time #{k})")
                elif self._first(("G408", r.id, "warn")):
                    self._call(r, "G408", "VERBAL WARNING", "picked up the opponent's NECTAR")
            # G403: powered movement in the transition
            if phase == "transition" and self.match.t > 0.5:
                moving = [m.name for m in r.motors.values() if abs(getattr(m, "applied", 0.0)) > 0.05]
                if moving and self._first(("G403", r.id, "warn")):
                    self._call(r, "G403", "VERBAL WARNING",
                               "powered motors during the AUTO-TELEOP transition: " + ", ".join(moving[:4]))
        # G421: pins
        for (pid, qid), p in list(self._pins.items()):
            if now - p["last"] > 1.0:
                del self._pins[(pid, qid)]
                continue
            pinned = next(r for r in w.robots if r.id == qid)
            pinned_against = now - self._static_t.get(qid, -9) < 0.3 or self._near_field(pinned)
            if pinned_against:
                p["against"] += dt
            if p["against"] >= PIN_TIME * (p["called"] + 1):
                pinner = next(r for r in w.robots if r.id == pid)
                p["called"] += 1
                extra = "" if p["called"] == 1 else f" (still pinning: {p['against']:.0f} s)"
                self._call(pinner, "G421", "MAJOR FOUL",
                           f"pinned the {pinned.alliance} robot against the field for more than 3 s{extra}", MAJOR)
