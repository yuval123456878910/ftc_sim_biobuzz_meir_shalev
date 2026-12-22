# Plugins

A plugin adds something of your own to the simulator: a window, a mouse tool, drawings on the field, menu entries, keys,
or code that runs when something happens. It is one Python file in this folder.

**Use one:** open the **Plugins** menu and click it. Its windows are also in the **Window** menu, its tools in **Tools**.

**Make one:** **Plugins > Make a new plugin...** gives you a small working plugin. Change the file, press **F5**, and see
the result.

**Get one from someone:** **Plugins > Add a plugin...** (a `.py` or `.zip`). A plugin is a program that can do anything on
your computer, so only turn on plugins from people you trust. The simulator asks before the first time.

**Get one from GitHub:** copy the link, then **Plugins > Add from GitHub...**. It can be a repository, or a folder or a `.py` file
in it. The repository has to be public. **Plugins > Update GitHub plugins** looks for newer versions, and asks before it changes
anything. Nothing is updated by itself.

**Share yours:** send the file, or put it on GitHub (see [DOCUMENTATION.md](../DOCUMENTATION.md#put-it-on-github)). This folder isn't uploaded to GitHub, except for the examples and this guide.

New to this? [DOCUMENTATION.md](../DOCUMENTATION.md) makes one step by step.

## The smallest plugin

```python
"""My plugin

What it does (this text is shown in the Plugins menu)."""


def setup(sim):
    win = sim.window("My window")
    win.text(lambda: f"The robot is at {sim.robot.x:.0f}, {sim.robot.y:.0f}")
    win.button("Say hello", lambda: sim.status("Hello!"))
```

`setup(sim)` runs once, when the plugin is turned on. When it is turned off, everything it added goes away. If you need to
do something then (close a file), add a function `teardown(sim)`.

If your code has an error, only your plugin turns off. The message at the bottom has the line number, and
**Plugins > Show plugin errors...** has the rest.

Positions are in **inches**, the middle of the field is `0, 0`. Angles you give are in degrees; `sim.robot.th` is in radians.

## Windows

```python
def setup(sim):
    win = sim.window("Everything", width=0.4)          # the user can drag and close it
    win.heading("A TITLE")
    win.text("Text that stays the same", color="green")
    win.text(lambda: f"Time {sim.time:.1f}")           # a function: updated 10 times a second
    win.button("One button", lambda: sim.status("clicked"))
    win.buttons([("Left", lambda: sim.status("left")), ("Right", lambda: sim.status("right"))])
    win.toggle_button("Lights", False, lambda on: sim.status(f"lights {on}"))
    win.choice("Color", ["red", "blue"], "red", lambda c: sim.status(c))
    win.number("Power", 0.5, lambda v: sim.status(f"{v}"), step=0.1, low=0, high=1)
    win.text_box("Team", "12345", lambda t: sim.status(t))
    win.graph([("x", lambda: sim.robot.x), ("y", lambda: sim.robot.y, "yellow")], seconds=10)
    win.space()
```

* `win.image("picture.png", height=0.15)`: a picture next to your plugin file.
* `win.clear()` removes the rows. `win.open()`, `win.close()` and `win.is_open`.
* The screen is about 1.78 wide and 1.0 high in window sizes.

## Mouse tools and drawing on the field

```python
def setup(sim):
    spots = []
    sim.tool("Mark a spot", on_click=lambda x, y: spots.append((x, y)), tip="Click the field.")

    def draw(d):                                       # runs every frame
        d.path(spots, "yellow")
        for x, y in spots:
            d.circle(x, y, 4, "red")
            d.text(x, y, f"{x:.0f}, {y:.0f}")

    sim.overlay("my spots", draw)                      # Tools > Show my spots
    sim.menu("Clear my spots", spots.clear)            # an entry in the Tools menu
    sim.key("f8", spots.clear)
```

* A tool can have `on_click`, `on_drag`, `on_release`, `on_move` (all get `x, y`) and `on_pick`.
* `d.line`, `d.path`, `d.circle`, `d.rect`, `d.arrow`, `d.text`. Give `z=` for a height above the floor.
* Colors: white, red, green, blue, yellow, orange, purple, cyan, pink, gray, black, or `(r, g, b)` with values 0 to 1.
* 3D objects: `box = sim.entity(0, 0, 5, model="cube", scale=(10, 10, 10))`, moved with `sim.place(box, x, y, z, heading)`. They
  are only for the eye: the robot drives through them.

## When something happens

```python
def setup(sim):
    sim.on("shot_result", lambda shot: sim.log(shot["result"]))
    sim.on("tip", lambda alliance: sim.status(f"{alliance} hive tipped!"))
```

| Event | Your function gets | When |
|---|---|---|
| `frame` | seconds since the last one | every picture on the screen |
| `step` | seconds (1/120) | every physics step. Keep it very short |
| `gamepad` | gamepad 1, gamepad 2 | after the sticks and keys are read, before your robot code sees them: you can change them |
| `shot` | the shot | a ball leaves the shooter |
| `shot_result` | the shot, with `result` and `miss` | it is known where the ball went |
| `intake` | the ball and where from | the robot picks up a ball |
| `contact` | where and how fast, with `what` (`the field wall`, `a FLOWER`, `a HIVE leg`) | the robot bumps into something |
| `foul` | the foul | the referee calls a penalty |
| `tip` | `"red"` or `"blue"` | a HIVE tips |
| `phase` | `auto`, `transition`, `teleop`, `settle`, `done`, `idle` | the match goes on |
| `opmode` | name, `init` / `running` / `stopped` / `finished` | the OpMode changes state |
| `robot` | the robot's settings | another robot is loaded |
| `reset` | nothing | the field is reset |

## What you can read and do

| | |
|---|---|
| `sim.robot` | `x`, `y`, `th`, `vx`, `vy`, `w` (turning), `stored` (balls inside), `alliance`, `cfg` (its settings) |
| `sim.balls` | `[(kind, x, y, z)]` of the balls on the field. kind: `pollen`, `red nectar`, `blue nectar` |
| `sim.match` | `phase`, `time_left()`, `score()` |
| `sim.telemetry`, `sim.opmode` | the telemetry lines; the OpMode's name and state |
| `sim.gamepad1`, `sim.gamepad2` | `left_stick_x`, `a`, `right_bumper` ... |
| `sim.time` | the simulator's clock |
| `sim.move_robot(x, y, heading)` | put the robot somewhere |
| `sim.add_ball("pollen", x, y)` | also `"red nectar"`, `"blue nectar"`, or `"nectar"` for your alliance's color |
| `sim.run_opmode("Name")`, `sim.stop_opmode()` | run robot code |
| `sim.status(text)`, `sim.log(text)` | the message at the bottom; the EVENTS list |
| `sim.get("key", default)`, `sim.set("key", value)` | remember something for next time |
| `sim.world`, `sim.app` | everything else in the simulator. These parts can change in a new version |

## Good to know

* `frame`, `step` and drawing run on the simulator's own time: slow code makes the simulator slow. The Plugins menu
  shows "slow" next to a plugin that takes more than 6 ms per picture. Never use `time.sleep()` or wait for the internet there.
* A bigger plugin can be a folder with an `__init__.py`; use `from .other_file import ...` for its other files.
* A plugin can only use the Python packages that come with the simulator.
* The simulator doesn't start because of a plugin? Start it with `run.bat --no-plugins` (or `./run.sh --no-plugins`).
