# How to make plugins and libraries

There are two ways to add your own things. They are for different jobs:

| | **Plugin** | **Library** |
|---|---|---|
| Changes | the simulator: windows, tools, drawings | your robot code: classes you use in many OpModes |
| Language | Python | Java |
| File | `.py` in `plugins/` | `.jar` in `java_libs/` |
| Works on the real robot | no | yes |
| Example | a window with a map of your shots | your own `SlowMode` or `Lift` class |

* [Part 1: make a plugin](#part-1-make-a-plugin)
* [Part 2: make a library](#part-2-make-a-library)

---

# Part 1: make a plugin

This makes a plugin that marks where you shot from: green when the ball went in, red when it missed.

### Step 1: start with a working plugin

1. In the simulator, choose **Plugins > Make a new plugin...** and name it `Shot map`.
2. A small window opens: your plugin already works. Its file is `plugins/shot_map.py`.
3. Open that file in any text editor (Notepad, VS Code...).

### Step 2: a window

Replace everything in the file with this, save, and press **F5** in the simulator:

```python
"""Shot map

Marks where you shot from: green = in, red = missed."""


def setup(sim):
    shots = []                                   # (x, y, did it go in)

    win = sim.window("Shot map", width=0.3)
    win.text(lambda: f"Shots: {len(shots)}")
```

* The text at the top is the name and the explanation in the Plugins menu.
* `setup(sim)` runs once, when the plugin is turned on. `sim` is how you reach the simulator.
* `lambda:` makes a small function. The window asks it again 10 times a second, so the number stays up to date.

### Step 3: do something when a shot lands

Add this under the last line, with the same spaces in front (it is still inside `setup`):

```python
    def shot_result(shot):
        spot = shot["robot_pose"]
        shots.append((spot["x"], spot["y"], shot["result"].startswith("SCORED")))

    sim.on("shot_result", shot_result)
```

The simulator now calls `shot_result` every time it knows where a ball went.

### Step 4: draw on the field

```python
    def draw(d):
        for x, y, scored in shots:
            d.circle(x, y, 4, "green" if scored else "red")

    sim.overlay("the shot map", draw)
```

`draw` runs for every picture on the screen, so keep it short. You can hide the drawing in the **Tools** menu.

### Step 5: a button and a key

```python
    def percent():
        good = sum(1 for x, y, scored in shots if scored)
        return f"In: {100 * good / len(shots):.0f}%" if shots else "In: -"

    win.text(percent)
    win.button("Clear (F8)", shots.clear)
    sim.key("f8", shots.clear)
```

Press F5, run an OpMode that shoots, and look at the field. That's a complete plugin.

### When it doesn't work

| You see | Do this |
|---|---|
| "The plugin had an error and is off now" | The message has the line number. Fix it and press **F5**: it turns on again by itself. **Plugins > Show plugin errors...** has the details |
| `IndentationError` | The spaces at the start of a line are wrong. Everything inside `setup` starts with 4 spaces |
| "slow" next to your plugin in the menu | `frame`, `step` or a drawing takes too long. Do less there |
| The simulator doesn't start | Start it with `run.bat --no-plugins` (Linux / macOS: `./run.sh --no-plugins`), then fix or delete the file |

### Give it to someone

Send them the `.py` file. They choose **Plugins > Add a plugin...**.

For a plugin with more than one file, make a folder in `plugins/` with an `__init__.py` that has `setup(sim)`, and send the
folder as a `.zip`.

### Put it on GitHub

Then others can add your plugin with a link, and get your newer versions too.

1. Make a **public** repository on [github.com](https://github.com/new).
2. Upload your plugin: **Add file > Upload files**. Any of these work:
   * one or more plugin files (`shot_map.py`) at the top of the repository, or in a folder `plugins/`;
   * a plugin folder with an `__init__.py`;
   * the repository itself is the plugin: `__init__.py` at the top.
3. Give people the link of the repository. They copy it and choose **Plugins > Add from GitHub...**.
4. When you upload a new version, they choose **Plugins > Update GitHub plugins**.

If your plugin needs more files (a picture, a second `.py`), use a folder with an `__init__.py`: a single `.py` file is copied
without the files next to it.

A plugin can do anything on a computer that a program can. Only use plugins from people you trust.

**Everything else a plugin can do** (all window rows, mouse tools, 3D objects, all events, saving values) is in
[plugins/README.md](plugins/README.md).

---

# Part 2: make a library

A library is a `.jar` file with Java classes. Make one when you want to use the same classes in several projects, or share
them with another team.

> **Only for one project?** Then you don't need a library. Put the class next to your OpModes in TeamCode: the simulator
> loads it with the rest.

You need a Java JDK. If you have Android Studio, you already have one.

### Step 1: write the classes

Make a new folder outside the simulator, for example `mylib`, with the file `src/myteam/SlowMode.java`:

```java
package myteam;

import com.qualcomm.robotcore.hardware.DcMotor;

/** Makes the robot slower while a button is held. */
public class SlowMode {
    private final double slow;

    public SlowMode(double slow) {
        this.slow = slow;
    }

    public double scale(double power, boolean held) {
        return held ? power * slow : power;
    }

    public void drive(DcMotor motor, double power, boolean held) {
        motor.setPower(scale(power, held));
    }
}
```

* Folders must match the package: `package myteam;` means the folder `myteam`.
* Pick your own package name. Don't use `org.firstinspires` or `com.qualcomm`: those belong to the FTC SDK, and the simulator
  refuses a library that is mostly made of them.
* Don't put OpModes in a library. The simulator only looks for `@TeleOp` and `@Autonomous` in your uploaded code.
* You can use the FTC classes (`DcMotor`, `HardwareMap`, `Gamepad`...). The simulator has its own version of them.

### Step 2: build the .jar

Open PowerShell in the `mylib` folder and run these lines. Change the first two if your folders are different:

```powershell
$sim = "$HOME\Desktop\ProjectFTCsimulator"
$jdk = "C:\Program Files\Android\Android Studio\jbr\bin"
& "$jdk\javac" --release 8 -encoding UTF-8 -Xlint:none -implicit:none -sourcepath "$sim\java_runtime\src" -d build (Get-ChildItem src -Recurse -Filter *.java).FullName
& "$jdk\jar" cf mylib.jar -C build .
```

On Linux or macOS:

```bash
SIM=~/ProjectFTCsimulator
javac --release 8 -encoding UTF-8 -Xlint:none -implicit:none -sourcepath "$SIM/java_runtime/src" -d build $(find src -name "*.java")
jar cf mylib.jar -C build .
```

You now have `mylib.jar`. Warnings are fine, errors are not. `-sourcepath` lets Java find the simulator's FTC classes, and
`--release 8` makes the kind of file that FTC projects use.

### Step 3: add it to the simulator

Choose **File > Upload library...** and pick `mylib.jar`. After you change the library, build it and upload it again: the new
one replaces the old one.

### Step 4: use it in an OpMode

```java
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import myteam.SlowMode;

@TeleOp(name = "Slow Mode Test")
public class SlowModeTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        SlowMode slow = new SlowMode(0.3);
        waitForStart();
        while (opModeIsActive()) {
            double power = slow.scale(-gamepad1.left_stick_y, gamepad1.left_bumper);
            telemetry.addData("power", power);
            telemetry.update();
        }
    }
}
```

Upload it with **File > Upload code files...**, press INIT and START, and push the stick (W). Hold the left bumper (Q) and
the number gets smaller.

### Step 5: use it on the real robot

1. In your FTC project, make the folder `TeamCode/libs` and put `mylib.jar` in it.
2. In `TeamCode/build.gradle`, add this line inside `dependencies { }`:

   ```groovy
   implementation files('libs/mylib.jar')
   ```
3. Press **Sync Now** in Android Studio.

When you upload that project to the simulator, it finds the library in `TeamCode/libs` and offers to add it.

### When it doesn't work

| You see | Do this |
|---|---|
| "Missing library: ..." in the left panel | Your code uses a library the simulator doesn't have. **File > Upload library...** |
| `package myteam does not exist` | The library isn't added, or the package name in the `import` is different |
| "it has no compiled classes in it" | The `.jar` is empty or has only source code. Do step 2 again and check that `build` has `.class` files |
| "it is part of the FTC SDK" | You can't replace the simulator's FTC classes. Use your own package name |
| `NoClassDefFoundError` when it runs | Your library uses another library. Upload that one too |
| It works here but not on the robot | Your library probably uses something Android doesn't have, like `java.awt` windows |

### Use a library someone else made

Road Runner, Pedro Pathing and others are the same kind of file (`.jar` or `.aar`). See **Libraries** in the
[README](README.md). Libraries that talk to real hardware, like navX, don't work in the simulator.
