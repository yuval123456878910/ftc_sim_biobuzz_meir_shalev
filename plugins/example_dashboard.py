"""Example: driver dashboard

A window with live numbers, a speed graph, a shot counter and buttons."""
import math


def setup(sim):
    shots = {"in": 0, "missed": 0}
    win = sim.window("Driver dashboard", width=0.38)

    def speed():
        return math.hypot(sim.robot.vx, sim.robot.vy)          # inches per second

    win.text(lambda: f"Position  {sim.robot.x:.0f}, {sim.robot.y:.0f} in     Heading  {math.degrees(sim.robot.th):.0f} deg")
    win.text(lambda: f"Balls in the robot: {len(sim.robot.stored)}")
    win.graph([("Speed in/s", speed, "cyan")], seconds=10, low=0)
    win.heading("SHOTS")
    win.text(lambda: f"In: {shots['in']}     Missed: {shots['missed']}")

    def shot_result(shot):
        shots["in" if shot["result"].startswith("SCORED") else "missed"] += 1

    def clear():
        shots.update({"in": 0, "missed": 0})

    sim.on("shot_result", shot_result)
    win.buttons([("Clear shots", clear), ("Robot to the middle", lambda: sim.move_robot(0, -36, 90))])
