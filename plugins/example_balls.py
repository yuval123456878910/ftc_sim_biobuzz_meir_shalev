"""Example: ball dropper

Tools > Drop balls: click the field to add balls. The key B drops one in front of the robot."""
import math


def setup(sim):
    kind = {"now": sim.get("kind", "pollen")}                  # what was picked last time
    win = sim.window("Ball dropper", width=0.28)

    def pick(k):
        kind["now"] = k
        sim.set("kind", k)

    def drop(x, y):
        if max(abs(x), abs(y)) < 70:                           # inside the walls
            sim.add_ball(kind["now"], x, y)

    def in_front():
        r = sim.robot
        drop(r.x + 18 * math.cos(r.th), r.y + 18 * math.sin(r.th))

    win.choice("Ball", ["pollen", "red nectar", "blue nectar"], kind["now"], pick)
    win.button("Drop one in front of the robot (B)", in_front)
    win.text(lambda: f"Balls on the field: {len(sim.balls)}")
    sim.tool("Drop balls", on_click=drop, tip="Click the field to add a ball.")
    sim.key("b", in_front)
