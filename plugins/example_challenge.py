"""Example: challenge route

Drive through the numbered rings as fast as you can. The HIVE's legs and floor bars are solid: go under it lengthwise."""
import math

RING = 9.0                 # inches: the middle of the robot has to get this close
PENALTY = 2.0              # seconds for every bump
MINE = "My route"
# x, y in inches. The first ring is the start, the last one is the finish.
ROUTES = {
    "Under the HIVE": [(0, -52), (0, 0), (0, 52), (46, 46), (46, -46), (0, -52), (0, 0), (0, 52)],
    "Around the HIVE": [(-46, -46), (46, -46), (46, 46), (-46, 46), (-46, -46)],
    "Figure 8": [(0, -50), (0, 0), (0, 46), (46, 42), (46, -42), (0, -46), (0, 0), (0, 46), (-46, 42), (-46, -42), (0, -50)],
}
# the solid bars on the floor between the HIVE's legs (x0, x1, y0, y1)
BARS = [(-24.7, -23.7, -19.5, 19.5), (23.7, 24.7, -19.5, 19.5)]


def setup(sim):
    my = [tuple(p) for p in sim.get("my_route", [])]
    best = sim.get("best", {})                                 # route name -> seconds
    st = {"route": sim.get("route", "Under the HIVE"), "next": None, "t0": None, "hits": 0, "last": "Press Go to the start"}

    def points():
        return my if st["route"] == MINE else ROUTES[st["route"]]

    def total():
        return sim.time - st["t0"] + PENALTY * st["hits"]

    # ------------------------------------------------------------ playing
    def cancel(text="Press Go to the start"):
        st.update(next=None, t0=None, hits=0, last=text)

    def go():
        """Robot on the start ring, facing ring 2. The clock starts when it leaves the ring."""
        p = points()
        if len(p) < 2:
            sim.status("This route needs 2 rings or more: Tools > Route: add rings, then click the field", error=True)
            return
        if sim.match.running:
            sim.status("Not during a match", error=True)
            return
        sim.move_robot(*p[0], math.degrees(math.atan2(p[1][1] - p[0][1], p[1][0] - p[0][0])))
        st.update(next=1, t0=None, hits=0, last="Go! The clock starts when you move")
        if sim.opmode[1] != "running":
            sim.status("INIT and START your TeleOp, then drive through the rings")

    def step(dt):
        if st["next"] is None:
            return
        p, r = points(), sim.robot
        if st["t0"] is None:
            if math.dist((r.x, r.y), p[0]) < 2.0:
                return
            st["t0"] = sim.time
        if math.dist((r.x, r.y), p[st["next"]]) > RING:
            return
        st["next"] += 1
        if st["next"] < len(p):
            return
        t, name, hits = total(), st["route"], st["hits"]
        text = f"Finished: {t:.2f} s" + (f" (with {hits} x {PENALTY:.0f} s for bumps)" if hits else "")
        if t < best.get(name, 1e9):
            best[name] = round(t, 2)
            sim.set("best", best)
            text += "  NEW BEST!"
        cancel(text)
        sim.status(text)
        sim.log(f"Challenge {name}: {t:.2f} s")

    def contact(c):
        if st["t0"] is not None:
            st["hits"] += 1
            sim.status(f"Bump: {c['what']}, +{PENALTY:.0f} s", error=True)

    sim.on("step", step)
    sim.on("contact", contact)
    sim.on("reset", cancel)
    sim.on("robot", lambda cfg: cancel())

    # ------------------------------------------------------------ the window
    win = sim.window("Challenge route", width=0.36)

    def pick(name):
        st["route"] = name
        sim.set("route", name)
        cancel()

    win.choice("Route", list(ROUTES) + [MINE], st["route"], pick)
    win.buttons([("Go to the start (F9)", go), ("Stop", cancel)])
    win.text(lambda: f"Time  {total():.1f} s" if st["t0"] is not None else st["last"], color="yellow")
    win.text(lambda: f"Ring {st['next'] + 1} of {len(points())}     Bumps: {st['hits']}" if st["next"] else f"{len(points())} rings")
    win.text(lambda: f"Best  {best[st['route']]:.2f} s" if st["route"] in best else "Best  -", color="green")
    sim.key("f9", go)

    # ------------------------------------------------------------ on the field
    def draw(d):
        for x0, x1, y0, y1 in BARS:                            # no way through here
            d.rect(x0 - 0.6, y0, x1 + 0.6, y1, "red", z=2.4)
        p = points()
        d.path(p, (1, 1, 1, 0.3))
        for i, spot in enumerate(p):
            if p.index(spot) != i and i != st["next"]:         # the route comes here twice: one ring
                continue
            now = i == st["next"]
            done = st["next"] is not None and i < st["next"] and spot not in p[st["next"]:]
            c = "green" if now else "gray" if done else "cyan"
            d.circle(*spot, RING, c, z=1.0 if now else 0.5)
            text = "/".join("START" if k == 0 else "FINISH" if k == len(p) - 1 else str(k + 1) for k, q in enumerate(p) if q == spot)
            d.text(*spot, text, c, z=9, size=1.2 if now else 0.9)
        if st["next"] is not None and math.dist((sim.robot.x, sim.robot.y), p[st["next"]]) > RING + 6:
            d.arrow(sim.robot.x, sim.robot.y, *p[st["next"]], "green", z=1.0)

    sim.overlay("the challenge route", draw)

    # ------------------------------------------------------------ your own route
    def new_best():
        best.pop(MINE, None)
        sim.set("best", best)
        sim.set("my_route", my)
        cancel()

    def add(x, y):
        if st["route"] != MINE:
            sim.status("Choose the route \"My route\" in the Challenge route window first", error=True)
        elif max(abs(x), abs(y)) > 60:
            sim.status("Too close to the wall", error=True)
        elif any(x0 - RING < x < x1 + RING and y0 - RING < y < y1 + RING for x0, x1, y0, y1 in BARS):
            sim.status("The HIVE's bar is in the way there", error=True)
        else:
            my.append((round(x, 1), round(y, 1)))
            new_best()

    def undo():
        if my:
            my.pop()
            new_best()

    def clear():
        my.clear()
        new_best()

    sim.tool("Route: add rings", on_click=add, tip="Click the field to add rings to \"My route\".")
    sim.menu("Route: remove the last ring", undo, tip="Only from \"My route\".")
    sim.menu("Route: remove all my rings", clear, tip="Only from \"My route\".")
