"""OpMode classes, @Autonomous / @TeleOp registration, loading user files and running them in lock-step
with the physics so results are repeatable."""
import importlib.util
import os
import sys
import threading
import traceback

from .hardware import ElapsedTime, Gamepad, HardwareMap, OpModeStopped, Telemetry

_REGISTRY = []
_CURRENT_FILE = None


def _register(kind, name, group, preselect, cls):
    cls._opmode_kind = kind
    cls._opmode_name = name or cls.__name__
    cls._opmode_group = group
    cls._preselect_teleop = preselect
    cls._opmode_file = _CURRENT_FILE
    _REGISTRY.append(cls)
    return cls


def Autonomous(name=None, group="", preselectTeleOp=""):
    if isinstance(name, type):                     # used as @Autonomous without ()
        return _register("auto", None, "", "", name)
    return lambda cls: _register("auto", name, group, preselectTeleOp, cls)


def TeleOp(name=None, group=""):
    if isinstance(name, type):
        return _register("teleop", None, "", "", name)
    return lambda cls: _register("teleop", name, group, "", cls)


def Disabled(cls):
    cls._opmode_disabled = True
    return cls


# --------------------------------------------------------------------------- context
class OpModeContext:
    """Connects one running OpMode to one robot. Hardware objects ask it if they may still act."""

    def __init__(self, robot, world):
        self.robot = robot
        self.world = world
        self.stop_requested = False
        self.started = False
        self.stop_time = None

    def writes_enabled(self):
        return not self.stop_requested

    def check_alive(self):
        # A stopped OpMode that keeps calling hardware gets killed after 1 sim second.
        if self.stop_requested and self.stop_time is not None and self.world.time - self.stop_time > 1.0:
            raise OpModeStopped()


# --------------------------------------------------------------------------- base classes
class OpMode:
    """Iterative OpMode: override init(), init_loop(), start(), loop(), stop()."""

    def __init__(self):
        self.hardwareMap = None
        self.telemetry = None
        self.gamepad1 = None
        self.gamepad2 = None
        self.time = 0.0
        self._ctx = None
        self._runtime = None

    def init(self):
        pass

    def init_loop(self):
        pass

    def start(self):
        pass

    def loop(self):
        pass

    def stop(self):
        pass

    def getRuntime(self):
        return self._runtime.seconds() if self._runtime else 0.0

    def resetRuntime(self):
        if self._runtime:
            self._runtime.reset()

    def requestOpModeStop(self):
        self._ctx.stop_requested = True
        self._ctx.stop_time = self._ctx.world.time


class LinearOpMode(OpMode):
    """Linear OpMode: override runOpMode() (or run_op_mode())."""

    def runOpMode(self):
        if type(self).run_op_mode is not LinearOpMode.run_op_mode:
            return self.run_op_mode()
        raise NotImplementedError("Override runOpMode(self)")

    def run_op_mode(self):
        pass

    # ---- these hand control back to the simulator for one physics step
    def _sync(self):
        self._runner._thread_sync()

    def waitForStart(self):
        while not self._ctx.started and not self._ctx.stop_requested:
            self._sync()

    def idle(self):
        self._sync()

    def opModeIsActive(self):
        if self._ctx.stop_requested or not self._ctx.started:
            return False
        self._sync()
        return not self._ctx.stop_requested

    def opModeInInit(self):
        if self._ctx.started or self._ctx.stop_requested:
            return False
        self._sync()
        return not self._ctx.started and not self._ctx.stop_requested

    def isStarted(self):
        return self._ctx.started

    def isStopRequested(self):
        return self._ctx.stop_requested

    def sleep(self, milliseconds):
        end = self._ctx.world.time + milliseconds / 1000.0
        while self._ctx.world.time < end - 1e-9 and not self._ctx.stop_requested:
            self._sync()

    # snake_case aliases for people who prefer Python style
    wait_for_start = waitForStart
    op_mode_is_active = opModeIsActive
    is_stop_requested = isStopRequested


# --------------------------------------------------------------------------- loading
def load_opmodes(folder):
    """Import every .py file in `folder` and return (autos, teleops, errors)."""
    global _CURRENT_FILE
    _REGISTRY.clear()
    errors = []
    # OpMode files may import helper files from the same folder (import my_drive_helpers)
    if folder not in sys.path:
        sys.path.insert(0, folder)
    for fn in sorted(os.listdir(folder)):
        if fn.endswith(".py") and fn[:-3] in sys.modules:
            del sys.modules[fn[:-3]]          # so edited helpers are re-read on reload
    for fn in sorted(os.listdir(folder)):
        if not fn.endswith(".py") or fn.startswith("_"):
            continue
        path = os.path.join(folder, fn)
        mod_name = f"user_opmode_{fn[:-3]}"
        _CURRENT_FILE = fn
        try:
            spec = importlib.util.spec_from_file_location(mod_name, path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
        except Exception:
            errors.append(f"{fn}:\n{traceback.format_exc(limit=3)}")
        finally:
            _CURRENT_FILE = None
    found = [c for c in _REGISTRY if not getattr(c, "_opmode_disabled", False)]
    autos = [c for c in found if c._opmode_kind == "auto"]
    teleops = [c for c in found if c._opmode_kind == "teleop"]
    return autos, teleops, errors


# --------------------------------------------------------------------------- runner
class OpModeRunner:
    """Runs one OpMode for one robot.

    LinearOpModes run on their own thread, but only one physics step at a time: every
    opModeIsActive()/sleep()/idle() waits for the simulator's next tick. That keeps them in
    lock-step with the simulation, so speeding up or pausing the sim just works.
    """

    def __init__(self, world, robot, cls, gamepad1, gamepad2, on_error=None, time_limit=None):
        self.world = world
        self.robot = robot
        self.cls = cls
        self.name = cls._opmode_name
        self.kind = cls._opmode_kind
        self.ctx = OpModeContext(robot, world)
        self.telemetry = Telemetry()
        self.gamepad1, self.gamepad2 = gamepad1, gamepad2
        self.on_error = on_error
        self.error = None
        self.state = "init"              # init -> running -> stopped
        self.time_limit = time_limit     # auto stops itself after this many seconds (like the DS 30s timer)
        self.start_time = None
        self._cond = threading.Condition()
        self._tick = 0
        self._thread_tick = 0
        self._thread = None
        self._thread_waiting = False
        ElapsedTime._clock = staticmethod(lambda: world.time)

        robot.reset_hardware()
        self.op = cls()
        self.op.hardwareMap = HardwareMap(self.ctx)
        self.op.telemetry = self.telemetry
        self.op.gamepad1, self.op.gamepad2 = gamepad1, gamepad2
        self.op._ctx = self.ctx
        self.op._runner = self
        self.op._runtime = ElapsedTime()
        self.linear = isinstance(self.op, LinearOpMode)
        if self.linear:
            self._thread = threading.Thread(target=self._thread_main, daemon=True, name=f"OpMode {self.name}")
            self._thread.start()
            self._wait_for_thread(timeout=2.0)
        else:
            self._call(self.op.init)

    # ---------------- thread side
    def _thread_main(self):
        try:
            with self._cond:
                self._thread_tick = self._tick
            self.op.runOpMode()
        except OpModeStopped:
            pass
        except Exception:
            self._report(traceback.format_exc())
        finally:
            with self._cond:
                self._thread_waiting = True
                self._thread_tick = 1 << 60
                self._cond.notify_all()
            self.ctx.stop_requested = True
            if self.state != "stopped":
                self.state = "finished"
            self._zero_outputs()

    def _thread_sync(self):
        """Called by the OpMode thread: wait until the simulator advanced one step."""
        self.ctx.check_alive()
        with self._cond:
            self._thread_tick = self._tick
            self._thread_waiting = True
            self._cond.notify_all()
            while self._tick == self._thread_tick and not self.ctx.stop_requested:
                self._cond.wait(0.25)
            self._thread_waiting = False
        self.ctx.check_alive()

    # ---------------- simulator side
    def _wait_for_thread(self, timeout=0.2):
        with self._cond:
            self._cond.wait_for(lambda: self._thread_tick >= self._tick and self._thread_waiting, timeout=timeout)

    def tick(self):
        """Advance the OpMode by one physics step (call BEFORE world.step)."""
        if self.state in ("stopped", "finished"):
            return
        if self.time_limit is not None and self.state == "running" and \
                self.world.time - self.start_time >= self.time_limit:
            self.stop()
            return
        if self.linear:
            with self._cond:
                self._tick += 1
                self._thread_waiting = False
                self._cond.notify_all()
            self._wait_for_thread(timeout=0.25)
        else:
            if self.state == "init":
                self._call(self.op.init_loop)
            elif self.state == "running":
                self._call(self.op.loop)
        if not self.linear:
            self.telemetry.update()

    def start(self):
        if self.state != "init":
            return
        self.state = "running"
        self.start_time = self.world.time
        self.op._runtime.reset()
        self.ctx.started = True
        if not self.linear:
            self._call(self.op.start)

    def stop(self):
        if self.state in ("stopped", "finished"):
            return
        self.ctx.stop_requested = True
        self.ctx.stop_time = self.world.time
        if not self.linear:
            self._call(self.op.stop)
        else:
            with self._cond:
                self._cond.notify_all()      # wake the thread so opModeIsActive() returns False
        self.state = "stopped"
        self._zero_outputs()

    def _zero_outputs(self):
        for m in self.robot.motors.values():
            m.power = 0.0
            m.target_velocity = None
            if m.mode == "RUN_TO_POSITION":
                m.mode = "RUN_USING_ENCODER"
        for s in self.robot.servos.values():
            if s.continuous:
                s.power = 0.0

    def _call(self, fn):
        try:
            fn()
        except OpModeStopped:
            pass
        except Exception:
            self._report(traceback.format_exc())
            self.stop()

    def _report(self, tb):
        self.error = tb
        print(f"[OpMode {self.name}] crashed:\n{tb}")
        if self.on_error:
            self.on_error(self, tb)
