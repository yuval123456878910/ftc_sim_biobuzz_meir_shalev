"""FTC BIOBUZZ 3D simulator.

    python main.py                       # default robot
    python main.py robots/my_robot.json  # your own robot config
"""
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from ursina import Ursina  # noqa: E402

ursina_app = Ursina(title="FTC BIOBUZZ Simulator", borderless=False, development_mode=False,
                    show_ursina_splash=False, size=(1600, 900))

from app.simulator_app import SimApp  # noqa: E402

config = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "robots", "default_robot.json")
sim = SimApp(ROOT, os.path.abspath(config))
ursina_app.run()
