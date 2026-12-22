"""Runs the team's Java OpModes.

How it works
------------
* java_runtime/src holds small look-alike versions of the FTC SDK classes (LinearOpMode, DcMotorEx,
  HardwareMap, GoBildaPinpointDriver, VisionPortal, AprilTagProcessor, ...). They are compiled once.
* Every .java file found under the opmodes folder (any sub-folders/packages) is compiled against them
  with javac. Classes marked @Autonomous / @TeleOp show up in the OpMode lists, like the Python ones.
* Running a Java OpMode starts `java ftcsim.Main run ...`. Its hardware calls arrive here over a text
  pipe and are carried out by the same Python device classes the Python OpModes use, so motors,
  sensors, odometry and AprilTags behave identically. Each opModeIsActive()/sleep()/idle() waits for
  exactly one physics step, so Java OpModes stay in lock-step with the simulation too.
"""
import glob
import hashlib
import numbers
import os
import shutil
import subprocess
import threading
import time
import traceback

from .hardware import (AngleUnit, CRServo, ColorSensor, DcMotor, DistanceSensor, DistanceUnit, GoBildaPinpointDriver,
                       HardwareMap, IMU, OpModeStopped, Pose2D, Servo, Telemetry, TouchSensor, WebcamName,
                       AprilTagProcessor)
from .opmode import OpModeContext

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNTIME_SRC = os.path.join(ROOT, "java_runtime", "src")
RUNTIME_OUT = os.path.join(ROOT, "java_runtime", "build", "classes")
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)

_KIND_CLASS = {"motor": DcMotor, "servo": Servo, "crservo": CRServo, "distance": DistanceSensor,
               "color": ColorSensor, "touch": TouchSensor, "imu": IMU, "camera": WebcamName,
               "odometry": GoBildaPinpointDriver}
_BUTTONS = ["a", "b", "x", "y", "left_bumper", "right_bumper", "dpad_up", "dpad_down", "dpad_left", "dpad_right",
            "start", "back", "guide", "left_stick_button", "right_stick_button"]
_AXES = ["left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y", "left_trigger", "right_trigger"]


# --------------------------------------------------------------------------- finding Java
_jdk_cache = None


def find_jdk():
    """Returns (javac, java) paths or None. Looks at JAVA_HOME, PATH, the usual install folders and
    Android Studio's bundled JDK (most FTC programmers already have that one)."""
    global _jdk_cache
    if _jdk_cache is not None:
        return _jdk_cache or None
    exe = ".exe" if os.name == "nt" else ""
    candidates = []
    if os.environ.get("JAVA_HOME"):
        candidates.append(os.path.join(os.environ["JAVA_HOME"], "bin"))
    w = shutil.which("javac")
    if w:
        candidates.append(os.path.dirname(os.path.realpath(w)))
    pats = ["C:/Program Files/Java/jdk*/bin", "C:/Program Files/Eclipse Adoptium/jdk*/bin",
            "C:/Program Files/Microsoft/jdk*/bin", "C:/Program Files/Zulu/zulu*/bin",
            "C:/Program Files/Android/Android Studio/jbr/bin", "C:/Program Files/Android/Android Studio/jre/bin",
            os.path.expanduser("~/AppData/Local/Programs/Android Studio/jbr/bin"),
            "/usr/lib/jvm/*/bin", "/Library/Java/JavaVirtualMachines/*/Contents/Home/bin",
            "/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin"]
    for p in pats:
        candidates += sorted(glob.glob(p), reverse=True)
    for d in candidates:
        javac, java = os.path.join(d, "javac" + exe), os.path.join(d, "java" + exe)
        if os.path.isfile(javac) and os.path.isfile(java):
            _jdk_cache = (javac, java)
            return _jdk_cache
    _jdk_cache = ()
    return None


def _run(cmd, timeout=180):
    return subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                          timeout=timeout, creationflags=NO_WINDOW)


def _sources(folder):
    out = []
    for dirpath, dirnames, files in os.walk(folder):
        dirnames[:] = [d for d in dirnames if not d.startswith(".") and d != "__pycache__"]
        out += [os.path.join(dirpath, f) for f in files if f.endswith(".java")]
    return sorted(out)


LIBS_DIR = os.path.join(ROOT, "java_libs")


def library_jars():
    """Libraries a team's code needs (java_libs/*.jar and *.aar): on the classpath to compile and to run.
    An .aar (Android library) is a zip with a classes.jar inside: that part is taken out."""
    import zipfile
    jars = sorted(glob.glob(os.path.join(LIBS_DIR, "*.jar")))
    for a in sorted(glob.glob(os.path.join(LIBS_DIR, "*.aar"))):
        out = os.path.join(LIBS_DIR, ".extracted", os.path.basename(a)[:-4] + ".jar")
        try:
            if not os.path.isfile(out) or os.path.getmtime(out) < os.path.getmtime(a):
                os.makedirs(os.path.dirname(out), exist_ok=True)
                with zipfile.ZipFile(a) as z, open(out, "wb") as f:
                    f.write(z.read("classes.jar"))
            jars.append(out)
        except (OSError, KeyError, zipfile.BadZipFile):
            continue
    return jars


def _stamp(files):
    h = hashlib.sha1()
    for f in files:
        st = os.stat(f)
        h.update(f"{f}|{st.st_mtime_ns}|{st.st_size}\n".encode())
    return h.hexdigest()


def _compile(javac, files, out_dir, classpath=None):
    """Compile `files` into out_dir unless nothing changed. Returns error text or None."""
    stamp_file = os.path.join(out_dir, ".stamp")
    libs = library_jars() if classpath else []
    stamp = _stamp(files + libs + ([classpath] if classpath and os.path.isfile(classpath) else []))
    if os.path.isfile(stamp_file) and open(stamp_file).read() == stamp:
        return None
    shutil.rmtree(out_dir, ignore_errors=True)
    os.makedirs(out_dir, exist_ok=True)
    argfile = os.path.join(out_dir, ".sources")
    with open(argfile, "w", encoding="utf-8") as f:
        f.write("\n".join('"' + p.replace("\\", "/") + '"' for p in files))
    cmd = [javac, "-encoding", "UTF-8", "-nowarn", "-Xlint:none", "-g", "-d", out_dir]
    if classpath:
        cmd += ["-cp", os.pathsep.join([classpath] + libs)]
    r = _run(cmd + ["@" + argfile])
    if r.returncode != 0:
        shutil.rmtree(out_dir, ignore_errors=True)
        return (r.stdout + r.stderr).strip()
    with open(stamp_file, "w") as f:
        f.write(stamp)
    return None


_ERR_RE = None


def _compile_skipping(javac, files, out_dir, runtime, folder, rounds=8):
    """Compile, leaving out files that fail (Android-only code, missing libraries, files that use them).
    Returns (files that compiled, [(skipped file, first error)]), or (None, javac output) if nothing compiles."""
    global _ERR_RE
    import re
    if _ERR_RE is None:
        _ERR_RE = re.compile(r"^(.+?\.java):\d+: error: (.*)$", re.M)
    skip_file = os.path.join(folder, ".java_skipped")
    rs = os.path.join(runtime, ".stamp")
    full = _stamp(files + library_jars() + ([rs] if os.path.isfile(rs) else []))
    if os.path.isfile(skip_file):                          # same sources as last time: reuse the skip list
        try:
            with open(skip_file, encoding="utf-8") as f:
                lines = f.read().split("\n")
            if lines[0] == full:
                skipped = [tuple(l.split("\t", 1)) for l in lines[1:] if "\t" in l]
                keep = [f for f in files if f not in {k for k, _ in skipped}]
                if keep and _compile(javac, keep, out_dir, classpath=runtime) is None:
                    return keep, skipped
        except OSError:
            pass
    keep, skipped, first_err = list(files), [], None
    for _ in range(rounds):
        err = _compile(javac, keep, out_dir, classpath=runtime)
        if not err:
            break
        first_err = first_err or err
        bad = {}
        for path, msg in _ERR_RE.findall(err):
            path = os.path.normcase(os.path.abspath(path if os.path.isabs(path) else os.path.join(folder, path)))
            bad.setdefault(path, msg)
        hit = [f for f in keep if os.path.normcase(os.path.abspath(f)) in bad]
        if not hit:
            return None, err
        for f in hit:
            skipped.append((f, bad[os.path.normcase(os.path.abspath(f))]))
            keep.remove(f)
        if not keep:
            return None, first_err
    else:
        return None, first_err
    try:
        with open(skip_file, "w", encoding="utf-8") as f:
            f.write(full + "\n" + "\n".join(f"{k}\t{m}" for k, m in skipped))
    except OSError:
        pass
    return keep, skipped


def _runtime(javac):
    """Compile the FTC SDK look-alike classes once (again only when they change)."""
    err = _compile(javac, _sources(RUNTIME_SRC), RUNTIME_OUT)
    if err:
        raise RuntimeError("Building the Java FTC runtime failed:\n" + err)
    return RUNTIME_OUT


# --------------------------------------------------------------------------- loading
class JavaOpMode:
    """Stands in for an OpMode class in the app's lists. The real class lives in the java process."""
    _java = True


def load_java_opmodes(folder):
    """Compile every .java file under `folder`. Returns (autos, teleops, errors)."""
    folder = os.path.abspath(folder)
    files = _sources(folder)
    if not files:
        return [], [], []
    jdk = find_jdk()
    if not jdk:
        import sys
        how = ("Linux: 'sudo pacman -S jdk-openjdk' (Arch, Omarchy, Manjaro) or 'sudo apt install openjdk-17-jdk' "
               "(Ubuntu, Debian). A 'jre' package alone is not enough: it has no javac."
               if sys.platform.startswith("linux") else
               "Install a JDK (17 or newer, e.g. from adoptium.net) or Android Studio.")
        return [], [], ["Found .java OpModes but no Java JDK (javac), so your Java OpModes can't load. " + how + " Then press Reload."]
    javac, java = jdk
    try:
        runtime = _runtime(javac)
    except Exception as e:
        return [], [], [str(e)]
    out_dir = os.path.join(folder, ".java_build")
    from . import java_consts                     # constants changed in the Constants tab: compile copies
    files, tuned = java_consts.tuned_sources(folder, files)
    files, skipped = _compile_skipping(javac, files, out_dir, runtime, folder)
    if files is None:
        return [], [], ["Java compile errors:\n" + _trim_javac(skipped.replace(folder + os.sep, ""))]
    cp = os.pathsep.join([runtime, out_dir] + library_jars())
    r = _run([java, "-cp", cp, "ftcsim.Main", "list", out_dir], timeout=60)
    autos, teleops, errors = [], [], []
    if r.returncode != 0:
        return [], [], ["Listing Java OpModes failed:\n" + (r.stdout + r.stderr)[-1500:]]
    for line in r.stdout.splitlines():
        f = line.split("\t")
        if f[0] == "ERR":
            errors.append(f"{f[1]}: {f[2] if len(f) > 2 else ''}")
        elif f[0] == "OP" and len(f) >= 8:
            cn, kind, name, group, pre, disabled, src = f[1:8]
            if disabled == "1":
                continue
            cls = type(cn.rsplit(".", 1)[-1], (JavaOpMode,), {
                "_java_class": cn, "_java_cp": cp, "_java_exe": java, "_java_dir": out_dir,
                "_opmode_kind": kind, "_opmode_name": name, "_opmode_group": group,
                "_preselect_teleop": pre, "_opmode_file": src})
            (autos if kind == "auto" else teleops).append(cls)
    if skipped:
        lines = [f"  {os.path.relpath(f, folder)}: {msg}" for f, msg in skipped]
        errors.append("Java: skipped files that can't compile in the simulator (the rest loaded):\n"
                      + "\n".join(lines[:12]) + ("\n  ..." if len(lines) > 12 else ""))
    return autos, teleops, errors


def _trim_javac(text, max_lines=40):
    lines = text.splitlines()
    if len(lines) > max_lines:
        lines = lines[:max_lines] + [f"... ({len(lines) - max_lines} more lines)"]
    return "\n".join(lines)


# --------------------------------------------------------------------------- running
def _num(s):
    return float(s)


def _fmt(v):
    if isinstance(v, bool):
        return "1" if v else "0"
    if v is None:
        return ""
    if isinstance(v, numbers.Integral):
        return str(int(v))
    if isinstance(v, numbers.Real):            # includes numpy floats
        return repr(float(v))
    return str(v)


def _gp_csv(g):
    vals = [f"{float(getattr(g, a, 0.0)):.4f}" for a in _AXES]
    vals += ["1" if g.__dict__.get(b, False) else "0" for b in _BUTTONS]
    return ",".join(vals)


class JavaOpModeRunner:
    """Same interface as sim.opmode.OpModeRunner (tick/start/stop/state/telemetry), for a Java OpMode."""

    linear = True

    def __init__(self, world, robot, cls, gamepad1, gamepad2, on_error=None, time_limit=None):
        self.world, self.robot, self.cls = world, robot, cls
        self.name = cls._opmode_name
        self.kind = cls._opmode_kind
        self.ctx = OpModeContext(robot, world)
        self.telemetry = Telemetry()
        self.gamepad1, self.gamepad2 = gamepad1, gamepad2
        self.on_error = on_error
        self.error = None
        self.state = "init"
        self.time_limit = time_limit
        self.start_time = None
        self.hw = HardwareMap(self.ctx)
        self.devices = {}
        self._cond = threading.Condition()
        # a request from the code and a physics step never run at the same time (the code may still be busy
        # while physics goes on: see tick)
        self.step_lock = threading.Lock()
        self._tick = 0
        self._java_tick = 0
        self._waiting = False          # java process is blocked in sync, waiting for the next tick
        self._done = False
        self._stderr = []
        self._syncs_after_stop = 0

        robot.reset_hardware()
        self.proc = subprocess.Popen(
            [cls._java_exe, "-Xss8m", "-cp", cls._java_cp, "ftcsim.Main", "run", cls._java_dir, cls._java_class],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace", bufsize=1, creationflags=NO_WINDOW)
        threading.Thread(target=self._pump_stderr, daemon=True).start()
        self._thread = threading.Thread(target=self._serve, daemon=True, name=f"Java {self.name}")
        self._thread.start()
        self._wait_for_java(timeout=8.0)      # JVM start + the OpMode's init code

    # ---------------- java side (runs on the bridge thread)
    def _pump_stderr(self):
        for line in self.proc.stderr:
            line = line.rstrip("\n")
            self._stderr.append(line)
            del self._stderr[:-200]
            print(f"[Java {self.name}] {line}")

    def _reply(self, s):
        try:
            self.proc.stdin.write(s + "\n")
            self.proc.stdin.flush()
        except (OSError, ValueError):
            pass

    def _serve(self):
        try:
            for line in self.proc.stdout:
                f = line.rstrip("\n").split("\t")
                op = f[0]
                if op == "S":
                    self._reply(self._sync())
                    continue
                if op == "T":
                    self._reply(self._state())
                    continue
                if op == "F":
                    self._reply("R")
                    break
                try:
                    with self.step_lock:
                        res = self._handle(op, f[1:])
                    self._reply("R\t" + res)
                except OpModeStopped:
                    self._reply("K")
                except Exception as e:
                    msg = f"{type(e).__name__}: {e}" if not isinstance(e, (KeyError, TypeError, ValueError)) \
                        else str(e).strip("'\"")
                    self._reply("E\t" + msg.replace("\n", "\x1f").replace("\t", " "))
        except Exception:
            self._report(traceback.format_exc())
        finally:
            self._finish()

    def _finish(self):
        with self._cond:
            self._done = True
            self._waiting = True
            self._cond.notify_all()
        self.ctx.stop_requested = True
        if self.state not in ("stopped",):
            self.state = "finished"
        self._zero_outputs()
        try:
            self.proc.wait(timeout=2)
        except Exception:
            self._kill()

    def _sync(self):
        """Java asked for the next physics step: wait for it, then send time/flags/gamepads."""
        if self.ctx.stop_requested:
            self._syncs_after_stop += 1
            if self._syncs_after_stop > 240 or (self.ctx.stop_time is not None and
                                                self.world.time - self.ctx.stop_time > 1.0):
                return "K"            # ignored the stop for too long
        else:
            with self._cond:
                self._java_tick = self._tick
                self._waiting = True
                self._cond.notify_all()
                while self._tick == self._java_tick and not self.ctx.stop_requested:
                    self._cond.wait(0.25)
                self._waiting = False
        return self._state()

    def _state(self):
        c = self.ctx
        return "R\t" + "\t".join([repr(float(self.world.time)), "1" if c.started else "0",
                                  "1" if c.stop_requested else "0",
                                  _gp_csv(self.gamepad1), _gp_csv(self.gamepad2)])

    def _device(self, kind, name):
        key = (kind, name)
        d = self.devices.get(key)
        if d is None:
            d = self.hw.get(_KIND_CLASS[kind], name)
            self.devices[key] = d
        return d

    def _handle(self, op, a):
        if op == "D":
            return self._device_call(a[0], a[1], a[2], a[3:])
        if op == "N":
            return "\x1e".join(f"{n}\x1d{k}" for n, k in self.hw.names().items())
        if op == "H":
            self._device(a[0], a[1])
            return ""
        if op == "L":
            self.telemetry.lines = a[0].split("\x1f") if a and a[0] else []
            return ""
        if op == "A":
            return self._apriltags(a[0])
        if op == "E":                              # ExposureControl: manual ms, or -1 = back to auto
            ms = float(a[1])
            exp = self.robot.__dict__.setdefault("cam_exposure", {})
            if ms < 0:
                exp.pop(a[0], None)
            else:
                exp[a[0]] = ms
            return ""
        if op == "G":                              # GainControl.setGain(0-255)
            self.robot.__dict__.setdefault("cam_gain", {})[a[0]] = int(float(a[1]))
            return ""
        if op == "P":                              # setCameraPose: x y z (in) yaw pitch roll (deg), FTC robot frame
            self.robot.__dict__.setdefault("cam_pose_code", {})[a[0]] = tuple(float(v) for v in a[1:7])
            return ""
        if op == "W":                              # AprilTagProcessor.setDecimation(d) (+ the camera width asked for)
            # the SDK shrinks the camera's picture by d; the simulator's picture is CAM_W wide, so a 1280 wide
            # camera with decimation 2 searches a picture as big as the simulator's own
            from .hardware import CAM_W
            width = float(a[2]) if len(a) > 2 and float(a[2]) > 0 else CAM_W
            self.robot.__dict__.setdefault("cam_decimation", {})[a[0]] = max(1.0, float(a[1]) * CAM_W / width)
            return ""
        if op == "Y":                              # camera: "fps", or the newest frame's "t mean spread" (processors)
            from .hardware import camera_frame
            cam = self._device("camera", a[0])
            comp = cam._comp() if hasattr(cam, "_comp") else self.robot.comp(a[0])
            if comp is None:
                return ""
            if a[1] == "fps":
                return repr(float(comp.get("fps", 30) or 30))
            if a[1] == "sizes":                        # a global shutter camera (OV9281) is 1280x800 native
                if comp.get("shutter") == "global":
                    return "1280x800 640x400 320x200"
                return "320x240 640x480 800x600 1280x720 1920x1080"
            fr = camera_frame(self.world, self.robot, comp)
            if fr.get("first"):
                return ""
            mean, spread = fr.get("stats") or (0.0, 0.0)
            return f"{float(fr['t'])!r} {float(mean)!r} {float(spread)!r} 1"
        if op == "V":                              # VoltageSensor.getVoltage(): the battery, sagging under load
            return repr(float(getattr(self.robot, "v_batt", 12.8)))
        if op == "I":                              # setLensIntrinsics(fx, fy, cx, cy) of the camera's AprilTag processor
            self.robot.__dict__.setdefault("cam_intrinsics", {})[a[0]] = (float(a[1]), float(a[3]), float(a[4]))
            return ""
        if op == "J":                              # VisionPortal.getFps() ("F" means the OpMode finished)
            c = self.robot.comp(a[0])
            fps = float(c.get("fps", 0) or 0) if c else 0.0
            return repr(float(fps if fps > 0 else 30.0))
        if op == "Q":
            if not self.ctx.stop_requested:
                self.ctx.stop_requested = True
                self.ctx.stop_time = self.world.time
            return ""
        if op == "X":
            self._report(a[0].replace("\x1f", "\n") if a else "unknown Java error")
            return ""
        raise ValueError(f"bad bridge request {op}")

    def _device_call(self, kind, name, method, args):
        d = self._device(kind, name)
        r = self.robot
        if method == "_color":
            d._check()
            n = d.getNormalizedColors()
            return f"{n.red / d.gain:.5f} {n.green / d.gain:.5f} {n.blue / d.gain:.5f} {d.getDistance(DistanceUnit.INCH):.4f}"
        if method == "_ypr":
            return repr(float(d.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)))
        if method == "_angvel":
            return repr(float(r.imu_rate))                 # what the gyro feels (bias, noise)
        if method == "_pose":
            d._check()
            x, y, h = r.odo                                # the pinpoint's own estimate, from its pods and gyro
            return " ".join(repr(float(v)) for v in (x, y, h, r.odo_vel[0], r.odo_vel[1], r.imu_rate))
        if method == "_setpose":
            x, y, h = (float(v) for v in args)
            d.setPosition(Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h))
            return ""
        if method in ("setTargetPosition", "setTargetPositionTolerance"):
            args = [int(round(float(args[0])))]
        else:
            conv = []
            for v in args:
                try:
                    conv.append(float(v))
                except ValueError:
                    conv.append(v)            # enum names: REVERSE, RUN_TO_POSITION, DEGREES ...
            args = conv
        fn = getattr(d, method, None)
        if fn is None:
            return ""                         # harmless no-op for anything not simulated
        return _fmt(fn(*args))

    def _apriltags(self, cam_name):
        cam = self._device("camera", cam_name)
        proc = AprilTagProcessor()
        proc._camera = cam
        dets = proc.getDetections()
        r = self.robot
        recs = ["-"]                          # (was the true robot pose: robotPose is now worked out per tag)
        for det in dets:
            p = det.ftcPose
            rp = det.robotPose
            est = [repr(float(v)) for v in rp] if rp is not None else ["nan", "nan", "nan"]
            px = [repr(float(det.center.x)), repr(float(det.center.y))] if det.center is not None else ["nan", "nan"]
            recs.append(" ".join([str(det.id)] + [repr(float(v)) for v in (p.x, p.y, p.z, p.yaw, p.pitch, p.roll,
                                                                              p.range, p.bearing, p.elevation)]
                                 + est + px))       # px: the tag's center in a 640x480 picture
        return "\x1e".join(recs)

    # ---------------- simulator side (main thread)
    def _wait_for_java(self, timeout=0.25):
        with self._cond:
            self._cond.wait_for(lambda: (self._waiting and self._java_tick >= self._tick) or self._done,
                                timeout=timeout)

    def tick(self):
        if self.state in ("stopped", "finished"):
            return
        if self.time_limit is not None and self.state == "running" and \
                self.world.time - self.start_time >= self.time_limit:
            self.stop()
            return
        with self._cond:
            busy = not self._waiting and not self._done     # still on its last loop (Thread.sleep, slow code)
            self._tick += 1
            if busy:
                return       # like a real robot: physics goes on with the motors as the code last set them
            self._waiting = False
            self._cond.notify_all()
        self._wait_for_java(timeout=0.03)

    def start(self):
        if self.state != "init":
            return
        self.state = "running"
        self.start_time = self.world.time
        self.ctx.started = True

    def stop(self):
        if self.state in ("stopped", "finished"):
            return
        self.ctx.stop_requested = True
        self.ctx.stop_time = self.world.time
        with self._cond:
            self._cond.notify_all()
        self.state = "stopped"
        self._zero_outputs()
        # give stop() / the end of runOpMode a moment, then make sure the JVM is gone
        threading.Thread(target=self._reap, daemon=True).start()

    def _reap(self):
        t0 = time.time()
        while time.time() - t0 < 1.5:
            if self.proc.poll() is not None:
                return
            time.sleep(0.05)
        self._kill()

    def _kill(self):
        try:
            if self.proc.poll() is None:
                self.proc.kill()
        except Exception:
            pass

    def _zero_outputs(self):
        for m in self.robot.motors.values():
            m.power = 0.0
            m.target_velocity = None
            if m.mode == "RUN_TO_POSITION":
                m.mode = "RUN_USING_ENCODER"
        for s in self.robot.servos.values():
            if s.continuous:
                s.power = 0.0

    def _report(self, tb):
        if self.error:
            return
        self.error = tb
        print(f"[OpMode {self.name}] crashed:\n{tb}")
        if self.on_error:
            self.on_error(self, tb)

    def __del__(self):
        self._kill()


def make_runner(world, robot, cls, gamepad1, gamepad2, on_error=None, time_limit=None):
    """Picks the Python or Java runner for an OpMode from either list."""
    if getattr(cls, "_java", False):
        return JavaOpModeRunner(world, robot, cls, gamepad1, gamepad2, on_error=on_error, time_limit=time_limit)
    from .opmode import OpModeRunner
    return OpModeRunner(world, robot, cls, gamepad1, gamepad2, on_error=on_error, time_limit=time_limit)
