"""Example: measuring tape

Tools > Measure: click the start, then click the end (or drag). Shows the distance and the angle."""
import math


def setup(sim):
    # a = start, b = end, follow = the end moves with the mouse until the second click
    m = {"a": None, "b": None, "follow": False}

    def click(x, y):
        if m["follow"]:                                        # the second click: this is the end
            m["b"], m["follow"] = (x, y), False
        else:
            m["a"] = m["b"] = (x, y)
            m["follow"] = True

    def move(x, y):
        if m["follow"]:
            m["b"] = (x, y)

    def release(x, y):
        if m["follow"] and math.dist(m["a"], (x, y)) > 3:      # it was a drag, not a click
            m["b"], m["follow"] = (x, y), False

    def pick():
        m["follow"] = False

    def draw(d):
        if m["a"] is None:
            return
        (x1, y1), (x2, y2) = m["a"], m["b"]
        d.arrow(x1, y1, x2, y2, "yellow", z=1)
        dist = math.hypot(x2 - x1, y2 - y1)
        d.text((x1 + x2) / 2, (y1 + y2) / 2, f"{dist:.1f} in  ({dist / 12:.1f} ft)\n{math.degrees(math.atan2(y2 - y1, x2 - x1)):.0f} deg",
               "yellow", z=10)

    def clear():
        m["a"] = m["b"] = None
        m["follow"] = False

    sim.tool("Measure", on_click=click, on_drag=move, on_move=move, on_release=release, on_pick=pick,
             tip="Click the start, then click the end.")
    sim.overlay("the measurement", draw)
    sim.menu("Clear the measurement", clear)
