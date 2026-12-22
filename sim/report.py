"""Run reports: a record of what the robot did, written so a person or an AI can see what to fix.

The Recorder is attached to a World (world.recorder). The world calls its hooks: a ball is launched,
picked up, the robot bumps into something. Each step it follows the balls in flight. For every shot it
works out whether the ball went into the HIVE cell opening, and if not, by how much and in which
direction it missed, what launch speed / flywheel speed would have hit, and how far off the aim was.

write() makes a Markdown report (for reading / pasting into an AI chat) and a JSON file with the raw data.
"""
import datetime
import json
import math
import os

from . import geometry as G

FREE, HELD, IN_CELL, IN_FLOWER, STAGED, GONE = 0, 1, 2, 3, 4, 5
GRAVITY = 386.1                   # in/s^2, same as the world
FLIGHT_TIMEOUT = 6.0              # a shot is judged after this long in the air / rolling
PATH_EVERY = 0.5                  # robot path sample period (s)


def _ft(inches):
    return f"{abs(inches) / 12:.1f} ft ({abs(inches):.0f} in)"


def _r(v, n=2):
    return round(float(v), n)


def _height_at(speed, pitch, dxy, k, dt=0.002):
    """Height of a ball (gravity + quadratic air drag, like the world) when it has flown dxy inches
    horizontally, relative to the launch point. None if it never gets that far."""
    vx, vz = speed * math.cos(pitch), speed * math.sin(pitch)
    x = z = 0.0
    for _ in range(int(4.0 / dt)):
        if x >= dxy:
            return z
        sp = math.hypot(vx, vz)
        f = max(0.0, 1.0 - k * sp * dt)
        vx *= f
        vz = vz * f - GRAVITY * dt
        x += vx * dt
        z += vz * dt
        if z < -200:
            return None
    return None


def _needed_speed(pitch, dxy, h, k):
    """Launch speed at this pitch that passes through (dxy, h), with drag. None if no speed works."""
    hi_v = 3000.0
    top = _height_at(hi_v, pitch, dxy, k)
    if top is None or top < h:
        return None
    lo_v = 1.0
    for _ in range(40):
        mid = (lo_v + hi_v) / 2
        z = _height_at(mid, pitch, dxy, k)
        if z is None or z < h:
            lo_v = mid
        else:
            hi_v = mid
    return hi_v


def _angles_that_hit(speed, dxy, h, k):
    """Low and high launch angles (deg) that reach (dxy, h) at this speed, with drag. None if none."""
    roots, prev = [], None
    for a10 in range(50, 860, 5):
        a = a10 / 10
        z = _height_at(speed, math.radians(a), dxy, k)
        d = None if z is None else z - h
        if prev is not None and d is not None and prev[1] is not None and (prev[1] < 0) != (d < 0):
            roots.append(_r(prev[0] + (a - prev[0]) * prev[1] / (prev[1] - d), 1))
        prev = (a, d)
    return [roots[0], roots[-1]] if roots else None


class Recorder:
    def __init__(self):
        self.listeners = []                   # callables(event, data): shot, shot_result, intake, foul (plugins)
        self.clear()

    def _tell(self, event, data):
        for fn in self.listeners:
            fn(event, data)

    # ------------------------------------------------------------------ run lifetime
    def clear(self, info=None):
        self.started = datetime.datetime.now()
        self.info = dict(info or {})          # robot / opmode / mode, filled by the app
        self.t0 = None
        self.shots = []
        self.flights = {}                     # ball index -> shot dict while it is followed
        self.intakes = []
        self.contacts = []
        self._contact = {}                    # robot id -> open contact episode
        self.errors = []
        self.telemetry = []                   # (t, [lines]) snapshots
        self.path = []
        self.events = []
        self.notes = []
        self.runs = []                        # OpModes that ran: name, kind, file, start, end, state
        self.fouls = []                       # penalties called by the referee (sim/referee.py)
        self._next_path = 0.0
        self._seen_events = set()

    def set_info(self, **kw):
        self.info.update(kw)

    def note(self, world, text):
        self.notes.append((_r(world.time), text))

    def opmode_started(self, world, name, kind, file):
        self.runs.append({"name": name, "kind": kind, "file": file, "init_t": _r(world.time),
                          "start_t": None, "end_t": None, "end": None})

    def opmode_running(self, world):
        if self.runs and self.runs[-1]["start_t"] is None:
            self.runs[-1]["start_t"] = _r(world.time)

    def opmode_ended(self, world, how):
        if self.runs and self.runs[-1]["end_t"] is None:
            self.runs[-1]["end_t"] = _r(world.time)
            self.runs[-1]["end"] = how

    def error(self, world, text):
        self.errors.append((_r(world.time), text))

    def snapshot_telemetry(self, world, lines):
        if lines and (not self.telemetry or self.telemetry[-1][1] != list(lines)):
            self.telemetry.append((_r(world.time), list(lines)))
            self.telemetry = self.telemetry[-60:]

    # ------------------------------------------------------------------ hooks from the world
    def on_launch(self, world, robot, comp, b, pos, vel, info):
        """A ball left a launcher."""
        if self.t0 is None:
            self.t0 = world.time
        hive = world.hives[robot.alliance]
        side = hive.up_side
        tgt = hive.to_world(0.0, side * G.HIVE_ARM_HALF, G.CELL_AXIS_UP)
        speed = math.sqrt(sum(v * v for v in vel))
        shot = {
            "n": len(self.shots) + 1, "t": _r(world.time), "robot": robot.cfg.get("name", "robot"),
            "alliance": robot.alliance, "ball": "POLLEN" if world.kind[b] == G.POLLEN else "NECTAR",
            "robot_pose": {"x": _r(robot.x), "y": _r(robot.y), "heading_deg": _r(math.degrees(robot.th), 1),
                           "vx": _r(robot.vx), "vy": _r(robot.vy)},
            "launch_point": [_r(p) for p in pos], "launch_velocity": [_r(v) for v in vel],
            "exit_speed": _r(speed, 1), "pitch_deg": _r(info["pitch_deg"], 1), "yaw_deg": _r(info["yaw_deg"], 1),
            "launcher": comp.get("name"), "launcher_settings": {
                k: comp.get(k) for k in ("pos", "yaw", "pitch", "max_speed", "motor", "feeder", "hood", "feed_interval")},
            "flywheel": info.get("flywheel"),
            "target": {"hive": hive.alliance, "cell": "rear (far from audience)" if side > 0 else "audience side",
                       "opening_center": [_r(v) for v in tgt], "side": side,
                       "opening_w": G.CELL_WIDTH, "opening_h": G.CELL_HEIGHT},
            "telemetry": list(info.get("telemetry") or (self.telemetry[-1][1] if self.telemetry else [])),
            "result": None, "closest": None, "plane": None, "track": [],
        }
        shot["diagnosis"] = self._diagnose(world, robot, comp, shot, pos, vel, tgt)
        self.shots.append(shot)
        self.flights[int(b)] = shot
        shot["_hive"] = hive
        shot["_tgt"] = tgt
        shot["_prev_local"] = hive.to_local(*pos)
        shot["_t_launch"] = world.time
        self._tell("shot", shot)

    def on_foul(self, world, foul):
        self.fouls.append(dict(foul))
        self._tell("foul", dict(foul))

    def on_intake(self, world, robot, b, source):
        self.intakes.append({"t": _r(world.time), "robot": robot.cfg.get("name", "robot"),
                             "ball": "POLLEN" if world.kind[b] == G.POLLEN else "NECTAR",
                             "from": source, "robot_xy": [_r(robot.x, 1), _r(robot.y, 1)],
                             "stored_after": len(robot.stored)})
        self._tell("intake", self.intakes[-1])

    def on_contact(self, world, robot, what, push):
        """The robot was pushed back by a wall / hive leg / flower this step."""
        ep = self._contact.get(robot.id)
        if ep and ep["what"] == what and world.time - ep["_last"] < 0.15:
            ep["_last"] = world.time
            ep["end_t"] = _r(world.time)
            ep["max_push"] = max(ep["max_push"], _r(push, 3))
            return
        ep = {"t": _r(world.time), "end_t": _r(world.time), "what": what, "robot": robot.cfg.get("name", "robot"),
              "xy": [_r(robot.x, 1), _r(robot.y, 1)], "heading_deg": _r(math.degrees(robot.th), 0),
              "speed": _r(math.hypot(robot.vx, robot.vy), 1), "max_push": _r(push, 3), "_last": world.time}
        self._contact[robot.id] = ep
        self.contacts.append(ep)
        self._tell("contact", ep)

    def on_step(self, world):
        # follow shots in flight
        for b, shot in list(self.flights.items()):
            self._follow(world, b, shot)
        # robot path
        if world.robots and world.time >= self._next_path:
            self._next_path = world.time + PATH_EVERY
            r = world.robots[0]
            self.path.append({"t": _r(world.time, 1), "x": _r(r.x, 1), "y": _r(r.y, 1),
                              "heading": _r(math.degrees(r.th), 0), "speed": _r(math.hypot(r.vx, r.vy), 1),
                              "stored": len(r.stored)})
            self.path = self.path[-2000:]
        # world log (hive tips, match phases)
        for ev in world.events[-5:]:
            key = (round(ev[0], 4), ev[1])
            if key not in self._seen_events:
                self._seen_events.add(key)
                self.events.append((_r(ev[0]), ev[1]))

    # ------------------------------------------------------------------ shot analysis
    def _follow(self, world, b, shot):
        st = int(world.state[b])
        p = world.pos[b]
        hive, tgt = shot["_hive"], shot["_tgt"]
        side = shot["target"]["side"]
        t = world.time - shot["_t_launch"]
        if len(shot["track"]) < 80 and (not shot["track"] or t - shot["track"][-1][0] >= 0.05):
            shot["track"].append([_r(t), _r(p[0], 1), _r(p[1], 1), _r(p[2], 1)])
        # closest approach to the opening center
        d = math.dist(p, tgt)
        if shot["closest"] is None or d < shot["closest"]["dist"]:
            shot["closest"] = {"dist": _r(d, 1), "t": _r(t), "pos": [_r(v, 1) for v in p]}
        # crossing the opening plane (the open end of the cell), moving into the cell
        lx, ly, lz = hive.to_local(*p)
        plx, ply, plz = shot["_prev_local"]
        shot["_prev_local"] = (lx, ly, lz)
        edge = G.HIVE_ARM_HALF
        if shot["plane"] is None and side * ply > edge >= side * ly and st == FREE or \
                (shot["plane"] is None and st == IN_CELL):
            k = 0.0 if st == IN_CELL else (side * ply - edge) / max(1e-9, side * ply - side * ly)
            cx, cz = plx + (lx - plx) * k, plz + (lz - plz) * k
            shot["plane"] = {"across": _r(cx, 1), "up": _r(cz - G.CELL_AXIS_UP, 1)}
        # outcome
        done = None
        if st == IN_CELL:
            in_target = int(b) in hive.cells.get(side, [])
            done = "SCORED in the target cell" if in_target else "went into a cell (not the target)"
        elif st == IN_FLOWER:
            done = "landed in a FLOWER"
        elif st == HELD:
            done = "was picked up again before it was judged"
        elif st == FREE:
            v = world.vel[b]
            on_floor = p[2] <= world.radius[b] + 0.05
            if (on_floor and math.hypot(v[0], v[1]) < 2.0) or t > FLIGHT_TIMEOUT:
                done = "MISSED"
        if done:
            shot["result"] = done
            if done == "MISSED":
                shot["landed"] = [_r(p[0], 1), _r(p[1], 1), _r(p[2], 1)]
            shot["flight_time"] = _r(t)
            shot["miss"] = self._miss(shot, tgt)
            del self.flights[b]
            self._tell("shot_result", shot)

    def _miss(self, shot, tgt):
        """Describe the miss from the shooter's point of view at the closest approach."""
        if shot["result"].startswith("SCORED"):
            return {"by_in": 0.0, "text": "hit"}
        lp = shot["launch_point"]
        hx, hy = tgt[0] - lp[0], tgt[1] - lp[1]
        hd = math.hypot(hx, hy) or 1.0
        fx, fy = hx / hd, hy / hd                      # toward the target, flat
        lx_, ly_ = -fy, fx                             # to the shooter's left
        cp = shot["closest"]["pos"]
        dx, dy, dz = cp[0] - tgt[0], cp[1] - tgt[1], cp[2] - tgt[2]
        along = dx * fx + dy * fy                      # + = past the target (long)
        left = dx * lx_ + dy * ly_                     # + = left of the target
        # distance outside the opening rectangle (half sizes), measured roughly in the opening's frame
        pl = shot.get("plane")
        if pl is not None:
            out_x = max(0.0, abs(pl["across"]) - G.CELL_WIDTH / 2)
            out_z = max(0.0, abs(pl["up"]) - G.CELL_HEIGHT / 2)
            by = math.hypot(out_x, out_z)
            how = "passed the opening plane " + ", ".join(filter(None, [
                f"{_ft(out_x)} to the {'side'}" if out_x > 0 else "",
                f"{_ft(out_z)} {'above' if pl['up'] > 0 else 'below'}" if out_z > 0 else ""])) if by > 0 else \
                "went through the opening but bounced out"
        else:
            by = max(0.0, shot["closest"]["dist"] - min(G.CELL_WIDTH, G.CELL_HEIGHT) / 2)
            how = "never reached the opening"
        words = []
        if abs(along) > 2:
            words.append(f"{_ft(along)} {'LONG (past the target)' if along > 0 else 'SHORT'}")
        if abs(left) > 2:
            words.append(f"{_ft(left)} to the {'LEFT' if left > 0 else 'RIGHT'}")
        if abs(dz) > 2:
            words.append(f"{_ft(dz)} {'too HIGH' if dz > 0 else 'too LOW'}")
        return {"by_in": _r(by, 1), "along_in": _r(along, 1), "left_in": _r(left, 1), "high_in": _r(dz, 1),
                "closest_in": shot["closest"]["dist"], "how": how,
                "text": f"missed by {_ft(by)}: " + (", ".join(words) if words else "close") + f" ({how})"}

    def _diagnose(self, world, robot, comp, shot, pos, vel, tgt):
        """What launch would have hit the opening center from here (gravity + air drag)."""
        dxy = math.hypot(tgt[0] - pos[0], tgt[1] - pos[1])
        h = tgt[2] - pos[2]
        out = {"target_flat_dist_in": _r(dxy, 1), "target_height_above_launch_in": _r(h, 1)}
        aim = math.degrees(math.atan2(tgt[1] - pos[1], tgt[0] - pos[0]))
        flat = math.hypot(vel[0], vel[1])
        shot_dir = math.degrees(math.atan2(vel[1] - robot.vy, vel[0] - robot.vx)) if flat > 1e-6 else aim
        err = (shot_dir - aim + 180) % 360 - 180
        out["aim_error_deg"] = _r(err, 1)
        out["aim_text"] = ("aimed straight at it" if abs(err) < 2 else
                           f"aimed {abs(err):.0f} deg to the {'LEFT' if err > 0 else 'RIGHT'} of the target")
        k = G.drag_k(G.POLLEN if shot["ball"] == "POLLEN" else G.RED_NECTAR)
        th = math.radians(shot["pitch_deg"])
        speed = shot["exit_speed"]
        need = _needed_speed(th, dxy, h, k)
        if need is not None:
            out["needed_exit_speed"] = _r(need, 1)
            out["speed_ratio"] = _r(speed / need, 2)
            fw = shot.get("flywheel") or {}
            max_speed = float(comp.get("max_speed", 300))
            if fw.get("max_tps"):
                out["needed_flywheel_tps"] = _r(need / max_speed * fw["max_tps"], 0)
            pct = (speed / need - 1) * 100
            out["speed_text"] = ("speed about right" if abs(pct) < 4 else
                                 f"ball {abs(pct):.0f} % too {'FAST' if pct > 0 else 'SLOW'} for this angle "
                                 f"(launched {speed:.0f} in/s, needed about {need:.0f} in/s"
                                 + (f" = flywheel ~{out['needed_flywheel_tps']:.0f} ticks/s"
                                    if "needed_flywheel_tps" in out else "") + ")")
        else:
            out["speed_text"] = (f"at {shot['pitch_deg']:.0f} deg no launch speed reaches the target from here "
                                 "(too flat, or too far with air drag); change the launch angle or get closer")
        # launch angles that would hit at the speed used
        out["angles_that_hit_at_this_speed_deg"] = _angles_that_hit(speed, dxy, h, k)
        return out

    # ------------------------------------------------------------------ output
    def summary_lines(self):
        out = []
        for s in self.shots:
            res = s["result"] or "still in the air"
            line = f"Shot {s['n']} at {s['t']:.1f} s: {res}"
            if s["result"] == "MISSED":
                line += f" - {s['miss']['text']}"
            line += f". {s['diagnosis']['aim_text'].capitalize()}; {s['diagnosis']['speed_text']}."
            out.append(line)
        return out

    def problems(self):
        """Short list of likely causes, for the top of the report."""
        out = []
        missed = [s for s in self.shots if s["result"] == "MISSED"]
        if missed:
            shorts = sum(1 for s in missed if s["miss"].get("along_in", 0) < -2)
            longs = sum(1 for s in missed if s["miss"].get("along_in", 0) > 2)
            sides = [s["diagnosis"]["aim_error_deg"] for s in missed]
            slow = [s for s in missed if s["diagnosis"].get("speed_ratio", 1) < 0.96]
            fast = [s for s in missed if s["diagnosis"].get("speed_ratio", 1) > 1.04]
            if shorts:
                out.append(f"{shorts} of {len(missed)} missed shots fell SHORT.")
            if longs:
                out.append(f"{longs} of {len(missed)} missed shots went LONG.")
            if slow:
                need = [s["diagnosis"].get("needed_flywheel_tps") for s in slow if s["diagnosis"].get("needed_flywheel_tps")]
                got = [s["flywheel"]["tps"] for s in slow if s.get("flywheel") and s["flywheel"].get("tps") is not None]
                out.append("Launch speed too low on " + f"{len(slow)} shot(s)" +
                           (f": flywheel ran ~{sum(got) / len(got):.0f} ticks/s, needed ~{sum(need) / len(need):.0f}" if need and got else "") + ".")
            if fast:
                out.append(f"Launch speed too high on {len(fast)} shot(s).")
            off = [e for e in sides if abs(e) >= 3]
            if off:
                lo_, hi_ = min(abs(e) for e in off), max(abs(e) for e in off)
                rng = f"{lo_:.0f}" if round(lo_) == round(hi_) else f"{lo_:.0f}-{hi_:.0f}"
                out.append(f"Aim was off by {rng} deg on "
                           f"{len(off)} shot(s) (robot heading / turret not pointed at the HIVE cell).")
        own = [f for f in self.fouls if not f.get("dummy")]
        if own:
            pts = sum(f["would_be_points"] for f in own)
            rules = ", ".join(sorted({f["rule"] for f in own}))
            out.append(f"PENALTIES: {len(own)} call(s) against your robot ({rules})"
                       + (f", worth {pts} points to the opponent" if pts else "") + " - see Penalties.")
        scored = sum(1 for s in self.shots if s["result"] and s["result"].startswith("SCORED"))
        if self.shots and not missed and scored:
            out.append(f"All {scored} judged shots scored.")
        if self.errors:
            out.append(f"The OpMode crashed / reported {len(self.errors)} error(s) - see Errors.")
        long_contacts = [c for c in self.contacts if c["end_t"] - c["t"] > 1.0]
        if long_contacts:
            out.append(f"The robot pushed against {', '.join(sorted({c['what'] for c in long_contacts}))} for over "
                       "1 s (stuck? a drive that never reached its target?).")
        if not self.shots and not self.intakes and not self.errors:
            out.append("Nothing happened: no shots, no intakes, no errors.")
        return out

    def to_dict(self, world=None):
        def clean(s):
            return {k: v for k, v in s.items() if not k.startswith("_")}
        return {
            "report": "FTC BIOBUZZ simulator run report",
            "created": self.started.isoformat(timespec="seconds"),
            "units": "inches, seconds, degrees. Field origin = center; +x toward the blue side, +y away from "
                     "the audience, z up. Heading 0 = +x, counter-clockwise positive.",
            "info": self.info,
            "sim_time_end": _r(world.time, 2) if world else None,
            "opmodes": self.runs,
            "problems": self.problems(),
            "shots": [clean(s) for s in self.shots],
            "penalties": self.fouls,
            "intakes": self.intakes,
            "contacts": [clean(c) for c in self.contacts],
            "errors": self.errors,
            "events": self.events,
            "notes": self.notes,
            "telemetry": self.telemetry,
            "robot_path": self.path,
        }

    def markdown(self, world=None):
        d = self.to_dict(world)
        info = d["info"]
        L = []
        L.append("# Robot simulator report")
        L.append("")
        L.append("Generated by the FTC BIOBUZZ simulator. Paste this into an AI chat together with your robot code "
                 "and ask: *what should I change so the robot does what I want?*")
        L.append("")
        L.append(f"- Created: {d['created']}  |  simulated time: {d['sim_time_end']} s")
        for k in ("mode", "robot_name", "robot_file", "alliance", "code_folder"):
            if info.get(k):
                L.append(f"- {k.replace('_', ' ').capitalize()}: {info[k]}")
        for r in d["opmodes"]:
            L.append(f"- OpMode: **{r['name']}** ({r['kind']}, file `{r['file']}`), INIT at {r['init_t']} s, "
                     f"START at {r['start_t']} s, ended {r['end'] or 'still running'}"
                     + (f" at {r['end_t']} s" if r['end_t'] is not None else ""))
        L.append(f"- Units: {d['units']}")
        L.append("")
        L.append("## What went wrong (summary)")
        L.append("")
        for p in d["problems"] or ["No problems found."]:
            L.append(f"- {p}")
        if self.shots:
            L.append("")
            L.append("## Shots")
            L.append("")
            for line in self.summary_lines():
                L.append(f"- {line}")
            L.append("")
            L.append("| # | time s | result | missed by | short(-)/long(+) in | left(+)/right(-) in | high(+)/low(-) in | "
                     "exit in/s | needed in/s | pitch deg | aim error deg | flywheel tps | needed tps | robot x,y,heading |")
            L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
            for s in self.shots:
                m, g = s.get("miss") or {}, s["diagnosis"]
                fw = s.get("flywheel") or {}
                rp = s["robot_pose"]
                L.append("| " + " | ".join(str(v) for v in [
                    s["n"], s["t"], s["result"] or "in air", f"{m['by_in']} in" if m.get("by_in") else "-",
                    m.get("along_in", ""), m.get("left_in", ""), m.get("high_in", ""), s["exit_speed"],
                    g.get("needed_exit_speed", "-"), s["pitch_deg"], g["aim_error_deg"],
                    fw.get("tps", "-"), g.get("needed_flywheel_tps", "-"),
                    f"{rp['x']}, {rp['y']}, {rp['heading_deg']}"]) + " |")
            L.append("")
            s0 = self.shots[0]
            tg = s0["target"]
            L.append(f"Target = the open end of the {tg['hive'].upper()} HIVE's raised cell ({tg['cell']}), "
                     f"a {tg['opening_w']:.0f} x {tg['opening_h']:.0f} in opening centered at "
                     f"{tg['opening_center']} (x, y, z in). 'Needed' values include gravity and air drag and aim at the center.")
            L.append("")
            L.append("Shot details (launch point and velocity in in / in/s; 'closest' = nearest point to the "
                     "opening center; 'at opening' = where the ball crossed the opening's plane, measured from "
                     "its center: across, up):")
            L.append("")
            for s in self.shots:
                fw = s.get("flywheel") or {}
                cl, pl = s.get("closest") or {}, s.get("plane")
                parts = [f"launch at {s['launch_point']} velocity {s['launch_velocity']} "
                         f"(pitch {s['pitch_deg']}, direction {s['yaw_deg']} deg)",
                         (f"flywheel '{fw.get('motor')}' {fw.get('tps')} ticks/s of max {fw.get('max_tps')} "
                          f"(code set {fw.get('mode')}, velocity {fw.get('target_tps_set')}, power {fw.get('power_set')})")
                         if fw else "no flywheel motor",
                         f"closest {cl.get('dist')} in at {cl.get('pos')}",
                         f"at opening {pl['across']}, {pl['up']} in" if pl else "never reached the opening",
                         "path (t s: x,y,z) " + "; ".join(f"{p[0]}:{p[1]},{p[2]},{p[3]}" for p in s["track"][::3][:10])]
                if s.get("telemetry"):
                    parts.append("telemetry: " + " | ".join(s["telemetry"][:8]))
                L.append(f"- Shot {s['n']}: " + "; ".join(parts))
            s0 = self.shots[0]
            L.append(f"- Launcher setup: `{json.dumps(s0['launcher_settings'])}`")
            L.append("")
        L.append("## Penalties")
        L.append("")
        if self.fouls:
            L.append("Rule numbers are from the BIOBUZZ Competition Manual, section 11.4. MINOR FOUL = 5 points and "
                     "MAJOR FOUL = 20 points for the OTHER alliance. 'sandbox' = practice, not scored.")
            L.append("")
            for f in self.fouls:
                who = "dummy robot" if f.get("dummy") else f["robot"]
                pts = (f"+{f['points']} to the opponent" if f["scored"] else
                       (f"would be +{f['would_be_points']}" if f["would_be_points"] else "no points"))
                L.append(f"- {f['t']} s ({f['phase']}): **{f['level']} {f['rule']}** ({f['title']}) - "
                         f"{who} ({f['alliance']}) {f['text']}. {pts}.")
        else:
            L.append("None.")
        L.append("")
        L.append("## Intake")
        L.append("")
        if self.intakes:
            L.append(f"{len(self.intakes)} ball(s) picked up: " + "; ".join(
                f"{i['t']} s {i['ball']} from {i['from']} at ({i['robot_xy'][0]}, {i['robot_xy'][1]}) -> {i['stored_after']} stored"
                for i in self.intakes[:40]))
        else:
            L.append("No balls picked up.")
        L.append("")
        L.append("## Bumps (robot pushed back by the field)")
        L.append("")
        if self.contacts:
            for c in self.contacts[:40]:
                L.append(f"- {c['t']}-{c['end_t']} s: {c['what']} at ({c['xy'][0]}, {c['xy'][1]}), heading "
                         f"{c['heading_deg']} deg, speed {c['speed']} in/s")
        else:
            L.append("None.")
        L.append("")
        L.append("## Field events")
        L.append("")
        L.append("\n".join(f"- {t:.1f} s: {e}" for t, e in d["events"]) or "None.")
        if self.errors:
            L.append("")
            L.append("## Errors")
            L.append("")
            for t, e in self.errors:
                L.append(f"At {t} s:")
                L.append("```")
                L.append(e.strip()[:3000])
                L.append("```")
        if self.notes:
            L.append("")
            L.append("## Notes")
            L.append("")
            L.extend(f"- {t} s: {n}" for t, n in self.notes)
        L.append("")
        L.append("## Telemetry (what the OpMode showed)")
        L.append("")
        if self.telemetry:
            for t, lines in self.telemetry[-15:]:
                L.append(f"- {t} s: " + " | ".join(lines[:20]))
        else:
            L.append("None.")
        L.append("")
        L.append("## Robot path (every 0.5 s)")
        L.append("")
        L.append("t s: x, y, heading deg, speed in/s, balls stored")
        L.append("")
        L.append("; ".join(f"{p['t']}: {p['x']},{p['y']},{p['heading']},{p['speed']},{p['stored']}" for p in self.path[-400:]))
        if info.get("robot_config"):
            L.append("")
            L.append("## Robot config (simulator)")
            L.append("")
            L.append("```json")
            L.append(json.dumps(info["robot_config"], indent=1)[:6000])
            L.append("```")
        L.append("")
        return "\n".join(L)

    def write(self, folder, world=None, stem=None):
        os.makedirs(folder, exist_ok=True)
        stem = stem or "report_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        md = os.path.join(folder, stem + ".md")
        js = os.path.join(folder, stem + ".json")
        with open(md, "w", encoding="utf-8") as f:
            f.write(self.markdown(world))
        with open(js, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(world), f, indent=1, default=str)
        return md, js
