"""FTC BIOBUZZ 3D simulator.

    python main.py                       # the robot used last (first time: robots/default_robot.json)
    python main.py robots/my_robot.json  # your own robot config
    python main.py --no-plugins          # without plugins (if one of them stops the simulator from starting)
"""
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

if sys.platform.startswith("linux"):
    # Linux desktops run an input method (IBus / Fcitx, always on with a Hebrew or other extra layout). Panda3D
    # sends its key presses through it, and it can swallow them: the keys then do nothing in the simulator.
    # The simulator only needs plain keys, so it opts out of the input method (only for this window).
    os.environ["XMODIFIERS"] = "@im=none"

from ursina import Ursina  # noqa: E402

ursina_app = Ursina(title="FTC BIOBUZZ Simulator", borderless=False, development_mode=False,
                    show_ursina_splash=False, size=(1600, 900),
                    vsync=False)   # vsync rounds a 20 ms frame up to 33 ms (and 37 ms up to 50 ms)

from app.simulator_app import SimApp, last_robot  # noqa: E402

# start with the robot used last; the first time with the generic one, which the example OpModes are made for
STARTUP_ROBOT = last_robot(ROOT) or os.path.join(ROOT, "robots", "default_robot.json")
args = [a for a in sys.argv[1:] if not a.startswith("--")]
config = args[0] if args else STARTUP_ROBOT
sim = SimApp(ROOT, os.path.abspath(config), plugins="--no-plugins" not in sys.argv)
ursina_app.run()
