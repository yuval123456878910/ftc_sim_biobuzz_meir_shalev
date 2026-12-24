"""doits

Rates how you played, like a chess game review: every shot, bump and foul gets !!, !, ?!, ? or ??, and you see what can be better."""
import math
import textwrap

# symbol -> (how good it is 0..100, color, meaning)
SYMBOLS = {
    "!!": (100, "cyan", "Brilliant"),
    "!": (100, "green", "Great"),
    "ok": (90, "gray", "Good"),
    "?!": (60, "yellow", "Not the best"),
    "?": (30, "orange", "Mistake"),
    "??": (0, "red", "Blunder"),
}
FAR_SHOT = 90.0            # inches: a ball that goes in from farther is brilliant
MOVING = 12.0              # in/s: so is one shot while driving
WIDE_MISS = 24.0           # inches: a miss by more is a blunder, by less than CLOSE_MISS only "not the best"
CLOSE_MISS = 4.0
HARD_BUMP, SOFT_BUMP = 40.0, 12.0      # in/s
IDLE, LONG_IDLE, ASLEEP = 4.0, 8.0, 20.0   # seconds without driving or shooting: ?!, ? and ??
FULL, CARRY = 4, 12.0                  # 4 balls is the limit of the rules; carrying them longer than 12 s wastes time


def ft(inches):
    return f"{inches / 12:.1f} ft"


def judge_shot(shot):
    """A finished shot -> (symbol, what happened, how to do it better, cause) or None when it doesn't count."""
    d, res = shot["diagnosis"], shot["result"]
    dist = ft(d["target_flat_dist_in"])
    pose = shot["robot_pose"]
    if res.startswith("SCORED"):
        if math.hypot(pose["vx"], pose["vy"]) >= MOVING:
            return "!!", f"Scored from {dist} while driving", "", ""
        if d["target_flat_dist_in"] >= FAR_SHOT:
            return "!!", f"Scored from far away, {dist}", "", ""
        return "!", f"Scored from {dist}", "", ""
    if res != "MISSED":
        if "picked up" in res:
            return None
        return "?!", f"The ball {res}", "Aim at the open side of the upper cell", "other"
    by = shot["miss"]["by_in"]
    sym = "??" if by > WIDE_MISS else "?!" if by < CLOSE_MISS else "?"
    what = f"Missed by {ft(by)} from {dist}"
    aim, ratio = d["aim_error_deg"], d.get("speed_ratio")
    if abs(aim) >= 3:
        return sym, what, f"Turn {abs(aim):.0f} deg more to the {'RIGHT' if aim > 0 else 'LEFT'}", "aim"
    if ratio is None:
        return sym, what, "No speed reaches it from here: raise the hood or drive closer", "far"
    if abs(ratio - 1) >= 0.04:
        slow, need = ratio < 1, d.get("needed_flywheel_tps")
        got = (shot.get("flywheel") or {}).get("tps")
        fix = (f"Flywheel {got:.0f} ticks/s, needs about {need:.0f}" if need and got is not None else
               f"Shoot {abs(1 / ratio - 1) * 100:.0f}% {'faster' if slow else 'slower'}")
        return sym, what, fix, "slow" if slow else "fast"
    if by > WIDE_MISS:
        return sym, what, "Aim and speed were about right: it bounced off, or the HIVE moved", "bounce"
    return sym, what, "Aim and speed were about right: stand still and try again", "close"


def judge_bump(c):
    v = c["speed"]
    sym = "??" if v >= HARD_BUMP else "?" if v >= SOFT_BUMP else "?!"
    return sym, f"Hit {c['what']} at {v:.0f} in/s", "Slow down earlier, or drive around it", "bump:" + c["what"]


def judge_foul(f):
    pts = f["would_be_points"]
    return "??" if pts >= 20 else "?", f"Foul {f['rule']}" + (f", {pts} points for them" if pts else ""), f["text"], "foul:" + f["rule"]


def accuracy(moves):
    return sum(SYMBOLS[m["sym"]][0] for m in moves) / len(moves) if moves else None


def advice(moves):
    """What can be better, the most expensive problem first."""
    groups = {}
    for m in moves:
        if m["cause"]:
            groups.setdefault(m["cause"], []).append(m)

    def mean(ms, fn):
        v = [x for x in (fn(m["data"]) for m in ms) if x is not None]
        return sum(v) / len(v) if v else None
    out = []
    for cause, ms in groups.items():
        n = len(ms)
        shots = f"{n} shot{'s' if n > 1 else ''}"
        if cause in ("slow", "fast"):
            need = mean(ms, lambda s: s["diagnosis"].get("needed_flywheel_tps"))
            got = mean(ms, lambda s: (s.get("flywheel") or {}).get("tps"))
            t = f"{shots} too {'weak' if cause == 'slow' else 'strong'}"
            t += f": flywheel ~{got:.0f} ticks/s, needs ~{need:.0f}" if need and got is not None else ""
            t += ". Wait until it is up to speed" if cause == "slow" else ". Use a lower speed from there"
        elif cause == "aim":
            e = mean(ms, lambda s: s["diagnosis"]["aim_error_deg"])
            a = mean(ms, lambda s: abs(s["diagnosis"]["aim_error_deg"]))
            side = f" too far {'LEFT' if e > 0 else 'RIGHT'}" if abs(e) > a * 0.7 else ", to both sides"
            t = f"{shots} aimed wrong by ~{a:.0f} deg{side}. Finish turning before you shoot"
        elif cause == "far":
            t = f"{shots} from too far or too flat. Drive closer or raise the hood"
        elif cause == "close":
            t = f"{shots} just missed. Stand still while shooting"
        elif cause == "bounce":
            t = f"{shots} bounced away. Wait until the HIVE is still, or shoot from another spot"
        elif cause == "other":
            t = f"{shots} went somewhere else than the upper cell"
        elif cause.startswith("bump:"):
            t = f"{n} bump{'s' if n > 1 else ''} into {cause[5:]}. Slow down earlier"
        elif cause.startswith("foul:"):
            t = f"{n}x foul {cause[5:]}: {ms[0]['data'].get('title') or ms[0]['fix']}"
        elif cause == "idle":
            t = f"Stood still for {sum(m['data'] for m in ms):.0f} s. Drive to the next ball while you think"
        else:
            t = f"Carried {FULL} balls for a long time {n}x. Shoot as soon as you are full"
        out.append((sum(SYMBOLS["ok"][0] - SYMBOLS[m["sym"]][0] for m in ms), t))
    return [t for _, t in sorted(out, key=lambda x: -x[0])]


def wrap(text, width, lines):
    out = textwrap.wrap(text, width)
    if len(out) > lines:
        out = out[:lines - 1] + [out[lines - 1][:width - 3] + "..."]
    return out


def setup(sim):
    g = {"on": False, "t0": 0.0, "end": None, "saved": True}
    moves, tips = [], {"text": "", "key": None}
    see = {"i": None}                                          # the move shown in the window (None = the newest)
    now = {"active": 0.0, "idle": None, "full": None}

    # ------------------------------------------------------------ the game
    def save():
        """Remember the accuracy, to see if you get better."""
        if not g["saved"] and len(moves) >= 3:
            sim.set("history", (sim.get("history", []) + [round(accuracy(moves))])[-8:])
        g["saved"] = True

    def new_game():
        save()
        moves.clear()
        g.update(on=True, t0=sim.time, end=None, saved=False)
        see["i"] = None
        now.update(active=sim.time, idle=None, full=None)

    def finish():
        if not g["on"]:
            return
        g.update(on=False, end=sim.time)
        a = accuracy(moves)
        if a is not None:
            todo = advice(moves)
            sim.status(f"doits: accuracy {a:.0f}%. " + (todo[0] if todo else "Nothing to fix!"))

    def opmode(name, state):
        if sim.match.running:                                  # a match is one game, from AUTO to the end
            return
        if state == "running":
            new_game()
        elif state in ("stopped", "finished"):
            finish()

    def phase(p):
        if p == "auto":
            new_game()
        elif p in ("done", "idle"):
            finish()

    def add(judged, x, y, data=None, t=None):
        sym, what, fix, cause = judged
        moves.append(dict(sym=sym, what=what, fix=fix, cause=cause, x=float(x), y=float(y), data=data,
                          t=(sim.time if t is None else t) - g["t0"]))
        return moves[-1]

    # ------------------------------------------------------------ the moves
    def shot(s):
        now.update(active=sim.time, full=None)

    def shot_result(s):
        late = g["end"] is not None and s["t"] <= g["end"] + 0.1     # still in the air when the game ended
        if not (g["on"] or late) or s["t"] < g["t0"] - 0.1:
            return
        j = judge_shot(s)
        if j:
            add(j, s["robot_pose"]["x"], s["robot_pose"]["y"], s, s["t"])

    def intake(b):
        if g["on"]:
            now["active"] = sim.time
            add(("ok", f"Picked up {b['ball']} from {b['from']}", "", ""), *b["robot_xy"], b)

    def contact(c):
        if g["on"]:
            add(judge_bump(c), *c["xy"], c)

    def foul(f):
        if g["on"] and not f["dummy"] and f["alliance"] == sim.robot.alliance:
            add(judge_foul(f), sim.robot.x, sim.robot.y, f)

    def tip(alliance):
        if g["on"] and alliance == sim.robot.alliance:
            add(("!!", "You tipped your HIVE!", "", ""), sim.robot.x, sim.robot.y)

    def step(dt):
        """Notices time that is wasted."""
        if not g["on"] or sim.match.phase in ("transition", "settle"):       # there the robot has to stand still
            now.update(active=sim.time, idle=None)
            return
        r, t = sim.robot, sim.time
        if math.hypot(r.vx, r.vy) > 3 or abs(r.w) > 0.3 or t < now["active"]:
            now["active"] = t
        still = t - now["active"]
        if still < IDLE:
            now["idle"] = None
        elif now["idle"] is None:
            now["idle"] = add(("?!", "", "Drive to the next ball or shoot", "idle"), r.x, r.y, still)
        if now["idle"]:
            now["idle"].update(sym="??" if still >= ASLEEP else "?" if still >= LONG_IDLE else "?!", what=f"Stood still for {still:.0f} s", data=still)
        if len(r.stored) < FULL:
            now["full"] = None
        elif now["full"] is None:
            now["full"] = t
        elif now["full"] >= 0 and t - now["full"] > CARRY:
            add(("?!", f"Carried {FULL} balls for {CARRY:.0f} s", "Shoot as soon as you are full", "carry"), r.x, r.y)
            now["full"] = math.inf                             # once, until the next shot
            return

    def frame(dt):
        if not g["on"] and not g["saved"] and not sim.app.recorder.flights:
            save()

    for event, fn in dict(shot=shot, shot_result=shot_result, intake=intake, contact=contact, foul=foul, tip=tip, step=step,
                          frame=frame, opmode=opmode, phase=phase).items():
        sim.on(event, fn)
    sim.on("reset", lambda: (finish(), moves.clear()))

    # ------------------------------------------------------------ the window
    win = sim.window("doits - game review", width=0.42)

    def title():
        a = accuracy(moves)
        return "Press START to play" if a is None and not g["on"] else "Accuracy -" if a is None else f"Accuracy {a:.0f}%"

    def counts():
        return "     ".join(f"{s}  {sum(m['sym'] == s for m in moves)}" for s in SYMBOLS)

    def lead():
        s, me = sim.match.score(), sim.robot.alliance
        return s[me]["total"] - s["blue" if me == "red" else "red"]["total"]

    def current():
        if not moves:
            return None
        return moves[-1] if see["i"] is None else moves[max(0, min(len(moves) - 1, see["i"]))]

    def move_text():
        m = current()
        if m is None:
            return "Your moves show up here."
        k = next(i for i, x in enumerate(moves) if x is m)
        out = [f"{k + 1}/{len(moves)}   {m['t']:.0f} s   {m['sym']}  {SYMBOLS[m['sym']][2]}"] + wrap(m["what"], 52, 1)
        return "\n".join(out + (wrap("Better: " + m["fix"], 52, 2) if m["fix"] else []))

    def better():
        key = (len(moves), moves[-1]["sym"] if moves else "", int(sim.time) if now["idle"] else 0)
        if key != tips["key"]:
            todo, lines = advice(moves), []
            for k, t in enumerate(todo[:4]):
                lines += [("   " if i else f"{k + 1}. ") + ln for i, ln in enumerate(wrap(t, 50, 2))]
            if not lines:
                lines = ["Nothing to fix. Clean game!" if moves else "-"]
            if moves and not g["on"] and not any(m["what"].startswith(("Scored", "Missed", "The ball")) for m in moves):
                lines.append("You didn't shoot at all.")
            tips.update(key=key if g["on"] else None, text="\n".join(lines[:8]))
        return tips["text"]

    def go(n):
        def f():
            if moves:
                i = len(moves) - 1 if see["i"] is None else see["i"]
                see["i"] = max(0, min(len(moves) - 1, i + n))
        return f

    def history():
        h = sim.get("history", [])
        return "Last games:  " + "  ".join(f"{a}%" for a in h) if h else "Last games:  -"

    win.text(title, color="yellow", size=1.1)
    win.text(counts)
    win.graph([("Your points - their points", lead, "white")], seconds=150, height=0.08)
    win.buttons([("Back", go(-1)), ("Next", go(1)), ("Newest", lambda: see.update(i=None))])
    win.text(move_text, lines=4, size=0.62)
    win.heading("WHAT CAN BE BETTER")
    win.text(better, lines=8, size=0.62)
    win.text(history, color="gray", size=0.6)

    # ------------------------------------------------------------ the symbols on the field
    def draw(d):
        cur, row = current() if see["i"] is not None else None, {}
        for m in moves[-40:]:
            if m["sym"] == "ok" and m is not cur:
                continue
            spot = (round(m["x"] / 8), round(m["y"] / 8))      # moves in the same place: next to each other
            k = row[spot] = row.get(spot, -1) + 1
            d.text(spot[0] * 8 + 6 * (k % 5), spot[1] * 8 - 6 * (k // 5), m["sym"], SYMBOLS[m["sym"]][1], z=4,
                   size=1.9 if m is cur else 1.3)
        if cur:
            d.circle(cur["x"], cur["y"], 9, SYMBOLS[cur["sym"]][1], z=0.6)
            land = (cur["data"] or {}).get("landed") if isinstance(cur["data"], dict) else None
            if land:                                           # where that ball ended
                d.arrow(cur["x"], cur["y"], land[0], land[1], SYMBOLS[cur["sym"]][1], z=0.6)

    sim.overlay("the chess symbols", draw)
