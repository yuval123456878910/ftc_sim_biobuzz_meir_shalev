"""Example: measuring tape

Tools > Measure: drag on the field to measure a distance and an angle."""
import math


def setup(sim):
    m = {"a": None, "b": None}

    def click(x, y):
        m["a"] = m["b"] = (x, y)

    def drag(x, y):
        m["b"] = (x, y)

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

    sim.tool("Measure", on_click=click, on_drag=drag, tip="Drag on the field.")
    sim.overlay("the measurement", draw)
    sim.menu("Clear the measurement", clear)
