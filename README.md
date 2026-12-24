# FTC BIOBUZZ 3D Simulator (Python)

A 3D simulator of the 2026-2027 FIRST Tech Challenge game **BIOBUZZ**, built from the competition manual (TU13).
It has the full field (HIVE structure with tipping HIVES, CELLS, FLOWERS, GARDENS, LOADING ZONES and alliance
areas) and all scoring elements. You can drive a robot, run your own autonomous and TeleOp code, and simulate a
whole match with live scoring.

## Install and run

You don't need Python installed. Start the simulator with the launcher for your system:

| System | Start it with |
|---|---|
| Windows | double-click `run.bat` (or run it in a terminal) |
| Linux / macOS | `./run.sh` in a terminal (once: `chmod +x run.sh` if needed) |
| Windows Git Bash / MinGW | `./run.sh` |

The first run downloads [uv](https://docs.astral.sh/uv/) (a small Python manager), a private Python 3.13 and the
packages from `requirements.txt` (about 120 MB to download, about 370 MB on disk) into this folder: `.tools/` and `venv/`. Nothing is
installed system-wide; delete those two folders to undo it. Later runs start right away, and the packages are
reinstalled by themselves when `requirements.txt` changes. If the download is not possible, the launchers use an
installed Python 3.10+ instead.

Both launchers open the robot you used last (the first time: `robots/default_robot.json`, which the example OpModes
are made for). Pick another in the **Robot** menu. Arguments go to `main.py`, so
`run.bat robots\default_robot.json` or `./run.sh robots/default_robot.json` starts with another robot.

If you already have Python 3.10+, the manual way still works:

```powershell
pip install -r requirements.txt
python main.py
```

### Linux notes

* Use `./run.sh`. If you downloaded the project as a ZIP (not `git clone`), run `sh run.sh` instead.
* `curl` or `wget` must be installed for the first-run download (most distributions have one).
* You need a desktop with OpenGL; any normal desktop install has it.
* To copy a run report to the clipboard, install `wl-clipboard` (Wayland) or `xclip` (X11). Without one the
  report is still saved in `reports/`.
* Keys: click inside the simulator window first so it has the keyboard. The simulator turns off the input method
  (IBus / Fcitx) for its own window, because it can swallow the key presses (common with a Hebrew or other extra
  keyboard layout). Letter keys work whatever layout is active.
* Gamepads: your user may need to be in the `input` group (`sudo usermod -aG input $USER`, then log in again).
* Java OpModes need a full JDK (with `javac`), not only a Java runtime (JRE):
  * Arch / Omarchy / Manjaro: `sudo pacman -S jdk-openjdk`
  * Ubuntu / Debian: `sudo apt install openjdk-17-jdk`

  Without a JDK, none of the Java OpModes (your team's code) appear, and the left panel
  says so.
* Laggy? The frame rate is in the bottom-right corner (30+ is fine). If the simulator says it draws "without a
  graphics driver" (software rendering), install your graphics card's driver: on Arch / Omarchy for example
  `sudo pacman -S mesa vulkan-intel` (Intel), `mesa vulkan-radeon` (AMD), or the `nvidia` packages (NVIDIA).

### macOS notes (not tested yet)

* Use `./run.sh` in Terminal, or `sh run.sh` if you downloaded the project as a ZIP.
* Works on Apple Silicon (M1-M4) and Intel Macs: the first run gets the right Python for your Mac.
* On a MacBook keyboard press **fn + F2** (switch gamepad) and **fn + F5** (reload OpModes).
* macOS may ask to allow Terminal to run downloaded programs, or ask for Input Monitoring permission for a
  gamepad: allow it in System Settings > Privacy & Security.
* Copying a run report to the clipboard uses `pbcopy`, which every Mac has.
* Java OpModes: Android Studio's built-in JDK is found by itself, or install a JDK 17+ (e.g. Temurin).
* On Retina screens the window or text may look smaller or bigger than on Windows.

Java OpModes also need a Java JDK (17 or newer). The simulator finds it through JAVA_HOME or PATH, in the usual
install folders, or Android Studio's built-in JDK, so if you already program your robot in Android Studio there
is nothing to install.

## Start here: use it with your own team's code

Works for any FTC team. No device names to type.

1. **File > Upload code folder...** and pick your FTC project (or its TeamCode folder). Your files are only read.
2. The simulator sees which device names your code uses and offers to **make a robot from it**. Say yes and give it a
   name. (Later: **Robot > Make a robot from my code...**)
3. Pick your OpMode on the left, press **INIT**, then **START**. Drive with W/A/S/D and the arrow keys, or a controller.
4. **Robot > Edit this robot...**: set your robot's size and weight, and where its sensors, intake and shooter sit. The
   code doesn't say that, so they start with typical values.

What it takes from your code: every device name and type, the motor directions, and from the names which motors are the
wheels (`leftFront`, `fl`, `back_right_drive`, `left_drive` ...), the intake and the shooter. It understands 4-wheel
mecanum and 2-wheel tank robots, names kept in constants, and a separate hardware class. Wheels called `motor1`,
`motor2` can't be guessed: pick them in the Robot Editor's Motors tab.

Every robot is a file in `robots/`, listed in the **Robot** menu. The one you used last opens next time.

**What runs:** 56 of FIRST's 65 official sample OpModes compile. Real values come from the simulated robot for motors,
servos, `IMU` and the older `BNO055IMU`, distance / color / touch sensors, goBILDA Pinpoint, SparkFun OTOS, Limelight
AprilTags and webcam AprilTags. `blackboard` carries values from autonomous to TeleOp.

**Accepted but does nothing:** LEDs, Blinkin, sounds, gamepad rumble, the browser side of FTC Dashboard, analog inputs
(always 0 V), and color-blob vision (never finds a blob).

**Doesn't work yet:** OctoQuad, navX, HuskyLens and Modern Robotics sensors, phone cameras, and `static` variables that
should survive from autonomous to TeleOp (each OpMode starts fresh here: use `blackboard`). An OpMode that needs
something missing is skipped, and the left panel says why.

**Libraries** (Road Runner, Pedro Pathing, FTCLib ...): if your code uses one the simulator doesn't have, the left panel
names it.

* When you upload your code folder, the simulator looks for the library on your PC (Android Studio keeps it there, and
  your `build.gradle` says which one) and offers to add it, with the libraries it needs itself.
* **File > Upload library...** adds a `.jar` or `.aar` file yourself. **File > Remove libraries...** takes one out.
* No Android Studio on this PC? Copy the files from the `java_libs/` folder of a PC where it works.
* Parts of the FTC SDK itself (OctoQuad, HuskyLens, Modern Robotics) can't be added this way: the real ones only work on
  a Control Hub. The same goes for libraries that talk to hardware, like navX.

Tested with small libraries, not with these big ones.

## goBILDA StarterBot (Mecanum) for BIOBUZZ

`robots/gobilda_starterbot.json` is goBILDA's FTC StarterBot with Mecanum Wheels (2026-2027), built from its
resource guide (CAD, assembly instructions and example code):

```powershell
python main.py robots\gobilda_starterbot.json
```

* **3D model:** the real CAD, reduced to about 335k triangles (`robots/models/gobilda_starterbot.ply`).
  The robot is 17.8 x 17.8 in and 12.2 in tall.
* **Hardware names match goBILDA's code:** `left_front_drive`, `right_front_drive`, `left_back_drive`, `right_back_drive`
  (19.2:1 motors), `intake` (50.9:1 motor driving the Gecko-wheel roller), `launcher` (1:1 motor, 28 ticks/rev),
  and the continuous servos `windmillServo` (feeds the launcher), `left_intake_servo` and `right_intake_servo`
  (the corner wheels). There is also the Control Hub `imu`.
* **How it scores:** it intakes over the front and launches out of the **back**, about 62 degrees up. With
  the launcher at goBILDA's 1250 ticks/s, put the robot's front against the audience wall under your CELL
  (x about -16 to -9.5 for red) and fire. 4 POLLEN there tips the HIVE.
* **goBILDA's example TeleOp** (`opmodes/java/starterbot/BioBuzzStarterbotTeleopMecanum.java`,
  "Mec BioBuzz StarterBot Teleop") runs unchanged: left stick drives, right stick turns, right trigger
  intakes, left trigger reverses, and holding the right bumper spins up the launcher. The windmill feeds
  once the launcher is above 1200 ticks/s.
* **StarterBot Red Auto** (`opmodes/java/starterbot/StarterBotRedAuto.java`) uses only the kit's sensors
  (drive encoders + IMU). It drives to the audience wall, launches the 4 pre-loads (tipping the HIVE), and
  parks in the LOADING ZONE. In the simulator it scores 37 points in auto.
* To rebuild the model from a newer CAD release: convert the STEP to GLB (`pip install cascadio`), then run
  `robots/models/make_starterbot_mesh.py in.glb out.ply` (it needs `fast-simplification` and `scipy`).

## Team robot: Meir Shalev

`robots/meir_shalev.json` was generated from the team's code (`FTC-Meir-Shalev/TeamCode`). It is the
StarterBot, with every name and direction from that code:

```powershell
python main.py robots\meir_shalev.json
```

* Drive: `frontLeft`, `frontRight`, `backLeft`, `backRight`. The code reverses the **right** side, so the
  config has `"mirrored_side": "right"`.
* `intake` motor, `shooter` (DcMotorEx, 6000 rpm, 28 ticks/rev), the `windmill` CR servo feeding the shooter, and
  `servoLeft` / `servoRight`: continuous servos configured as plain Servo (1.0 = spin, 0.5 = stop) that turn
  the intake side wheels.
* `FrontDistanceSencor` and `LeftDinstanceSensor` (spelled exactly like the code), the `imu`, and the
  Limelight 3A as a camera named `limelight`.
* Click **Upload folder...** and pick the `FTC-Meir-Shalev` folder. Main Controller, Parking,
  Drive Main, Motor Test, Wall Distance Test, List Hardware and Qr Main load; files that can only build on
  the robot (`SensorColor`, `servo_util`, `desktop/ConsoleInputPrinter`) are skipped with a note.
* Controls (from the code): gamepad 1 drives; on gamepad 2, hold **R2** to aim and shoot one ball,
  **R1** runs the windmill by hand, **cross** / **L1** runs the intake. Set **Keys: Both** to do it all from
  the keyboard (C = R2, E = R1, K = cross).
* Measure on the real robot and fix in the editor: the camera and distance sensor positions (a distance sensor mounted low reads less far: see *Sensors*).

## The modes (top-left buttons)

| Mode | What it is for |
|---|---|
| **Sandbox** | Free play. INIT / START / STOP any autonomous or TeleOp whenever you like. Each HIVE tip makes that alliance's human player enter one NECTAR into its LOADING ZONE (~1.5 s later), until all 5 are in. Drag the robot or any ball with the left mouse button (mouse wheel while dragging = rotate the robot). An autonomous stops itself after 30 s, like the Driver Station timer. |
| **Test bench** | Check the robot part by part, like on the pit table (see *Test bench* below). Your OpModes still run from the left panel. |
| **Match** | One full match: AUTO 0:30, an 8 s transition, then TELEOP 2:00 (the last 60 s is the endgame). Pick your AUTO and TELEOP and press **START MATCH**. The field and robots reset, your auto runs, then your TeleOp is initialized and started for you. The score is live, and FINAL appears when the match ends. The human player enters NECTAR into your LOADING ZONE automatically each time your HIVE tips (switch to manual with the HP button, then press **N**). A tip during AUTO unlocks a NECTAR that comes in when TELEOP starts. |

**Random start (like a real match):** with **Start: random** (the default), START MATCH puts every robot at a random
spot that follows rule G304: on its own ALLIANCE side (columns A-C for red, D-F for blue), touching the perimeter
wall (alliance wall, audience wall or back wall) with its back flat against it and facing straight away from
it, not in its LOADING ZONE, the GARDEN
or near a FLOWER, and not overlapping another robot. The 4 pre-loads go with it, and the IMU reads 0 at that spot
like a freshly powered robot. **New random start** moves the robots to a new spot right away, so you can try your
autonomous from different places; **Start: fixed** goes back to each robot's normal start position.
| **Robot Editor** | Four tabs on the left: **Robot** (size, drive type and speed, alliance, 3D model, start pose), **Motors**, **Servos** and **Components** (see *Motors, servos and components* below). **Load model...** imports your robot CAD (STL, OBJ, GLB/GLTF, PLY, 3MF). Then add sensors and mechanisms and **left-click on the robot** to place the selected one there. Fine-tune with the +/- buttons (hold Shift for bigger steps), the arrow keys / PageUp / PageDown, and `[` `]` to turn it. **Hardware names...** lists every name your code can pass to `hardwareMap.get(...)`. **Rename** changes a name everywhere in the robot config (drive motors, devices, and the mechanisms that use them). It then offers to replace the old name in your OpMode files under `opmodes/`. **Add a device** (Motor, Servo, CR servo, Distance, Color, Touch, IMU, Webcam, Pinpoint) asks for its name, like adding it in the Driver Station config; then go Back and left-click the robot to place it. **Add missing devices from my code** scans your OpModes for `hardwareMap.get(...)` names the robot doesn't have and lets you tick which ones to add (the type comes from the class in the call, e.g. `DcMotorEx` is a motor). Save writes the robot JSON. |

**Drive direction:** `drive.mirrored_side` says which side's motors are mounted mirrored: `"left"` (the
default, so your code reverses the left motors), `"right"`, or `"none"`. Match what your code's
`setDirection(REVERSE)` calls expect.

**Real webcams:** in the Components tab, a camera's **Model** picks a real camera.
- *goBILDA rolling 30fps* is the Rolling Shutter USB Camera (Sony IMX179).
- *goBILDA global 100fps* is the Global Shutter USB Camera (OmniVision OV9782, SKU 3122-0004-0001). The team robot uses this one.
- *ideal* keeps the old instant, blur-free camera.

**Lens, focus and calibration (the real problems).** Each goBILDA preset uses the lens from goBILDA's calibration file (`3122-0004-0001_calibrations.zip`).

At 640x480:

| Camera | fx (px) | Optical center (px) | Horizontal FOV |
|---|---|---|---|
| Global shutter | 545.6 | (350.6, 223.2), 31 px right of and 17 px above the picture center | 60.8° |
| Rolling shutter | 482.0 | | 67.2° |

The 70° goBILDA lists for the global shutter camera is the full 1280x800 picture; 640x480 crops the sides.

The camera picture is drawn through that lens, including the off-center optical axis. Three settings in the Components tab:
- **Focus (in)** is the distance the lens is focused at. Both goBILDA lenses are turned by hand, so the code can't change it: `FocusControl` reports *not supported*.
  - A tag nearer or farther than that distance is blurred: the blur circle = lens opening x focal length x |1/distance - 1/focus|.
  - A badly focused lens loses far tags first. For example, focused at 6 in, a tag 8 ft away is not found at all, and one at 4 ft reads 4.2-4.5 ft.
  - 0 = always sharp. The preset is 48 in.
  - The team robot (meir_shalev) is set to **14 in on purpose**, out of focus like the team reports for the real robot. Its Main Controller then finds a tag 4-6 ft away only now and then. Set Focus (in) to 48 for a well-focused lens.
  - **Test bench → Camera → Lens focus −/+** turns the lens while you watch the picture, like focusing on the Driver Station stream.
  - The Test bench picture blurs everything by its distance (it reads the depth of every pixel). While shooting, the code's pictures only blur the tags, each by its own distance: the same detections, much faster.
- **Calibration:** whether the robot code's AprilTag processor knows this lens.
  - The global shutter camera is **not** in the SDK's built-in list. Its calibration only arrives through goBILDA's `teamwebcamcalibrations.xml` on the Control Hub, or `setLensIntrinsics(fx, fy, cx, cy)` in code.
  - *not installed* (the preset): the code's pose math uses a centered lens with fx 578.272 (`SDK_GUESS_FX` in `sim/hardware.py`). The FTC docs only say the pose "will be inaccurate" without calibration, and don't give the SDK's fallback numbers, so this value is a guess.
  - Result: ranges read about 6 % long (4 ft reads 4.3 ft) and the bearing is about 3° off, because the real optical center is not in the middle.
  - *installed*: the code gets the true values.
  - `setLensIntrinsics(...)` in the code always wins.
  - **Test bench → Camera** shows what your code gets next to the real distance and bearing.
- **FOV:** the horizontal field of view at 640x480.

- **Exposure and gain (brightness and noise).** Brightness = exposure x gain. 20 ms at 1x gain (`LIGHT_MS`) is a normal picture under the field lights.
  - UVC gain 0-255 is taken as 1x-8x (`GAIN_MAX_X`).
  - Auto exposure uses the config's exposure (10 ms for the global camera) and raises the gain for the rest.
  - `ExposureControl.setExposure` and `GainControl.setGain` from your code (Java or Python) win.
  - Too bright clips the whites. Too dark sinks the tag into the noise: below about 0.12x brightness no tag is read. More gain = more grain (read and photon noise).
  - These numbers are estimates, not measured on the real camera. The Test bench shows the exposure, gain and how the picture looks.
  - Example: the team's 6 ms at gain 250 is 7.9x gain, so about 2.4x too bright and grainy. Tags are still read at the robot's distances.

PtzControl has no zoom (min = max = 100), like the real camera.

**Tags are found in the camera's picture.** For a real camera model, the simulator draws what that camera sees: from where it is mounted on the robot, with its yaw, pitch and field of view, at 640x480. The HIVE tags are real AprilTag 36h11 codes (IDs 30-45). OpenCV then looks for the tags in that picture and works out their pose from the tag corners, like the VisionPortal does on the robot. Your code's `getDetections()` gets exactly what was found. A tag that is too small, too steep, half hidden or blurred is simply not found. The **Test bench → Camera** tab shows the same picture.

A real camera only gets a new picture every 1/fps seconds, and the code sees it ~20-50 ms late (exposure plus AprilTag processing). While the robot turns, the picture is smeared for the exposure time before the tags are searched. A **rolling shutter** reads the rows top to bottom over ~0.9 of a frame, so the picture of a turning robot is also skewed, which shifts the bearing and the tag's angle.

Your code's tags come from the camera's **picture**: the simulator draws what the camera sees and searches it for tags, like the SDK.
- Pictures are drawn and searched at most 30 times a second (`PICTURES_PER_S`), even for the 100 fps camera. A Control Hub can't search 100 frames a second for AprilTags at 640x480 either.
- By default the picture is drawn all the time (*picture always (30+ fps)*). If that drops the app under 30 fps, or into slow motion, for 3 s, it falls back to drawing the picture only while shooting. That lasts 30 s, then it tries again; each further fallback lasts twice as long, up to 10 min. The status bar says when this happens.
- While the picture is not drawn, tags are checked with geometry: in view, facing the camera, not blocked, with the same frame rate, delay, blur, focus and brightness rules. This is more forgiving than the real picture; for example, a badly focused lens may still "find" tags.
- **Test bench → Camera → Tags** switches between *picture always (30+ fps)*, *picture while shooting* and *geometry only (fastest)*.
- While the picture is used, the simulation never runs further than one camera frame per screen frame.
- The *ideal* camera model always uses geometry, with no picture.
- Exposure comes from the robot config (**Exposure (ms)**) unless the code sets it with `portal.getCameraControl(ExposureControl.class)` (`setMode(Manual)` + `setExposure`). `GainControl.setGain` changes brightness and noise (see *Exposure and gain* above). `FocusControl` reports *not supported* (the lens is focused by hand). `WhiteBalanceControl` and `PtzControl` are accepted but change nothing.
- With the **Camera view** overlay on, the camera label shows how old the frame is and how many tags in view were not found.

**Limelight 3A:** add a camera (Webcam) device with the Limelight's name; `hardwareMap.get(Limelight3A.class, name)`
then returns a simulated Limelight. If the name is missing, or the device has another type (for example a distance sensor),
`get` throws "Unable to find a hardware device..." and the OpMode stops with that error; `tryGet` returns `null`.
Unlike a real robot, the sim lets the same camera device be read as either a `Limelight3A` or a `WebcamName`. Its AprilTag (fiducial) results use the camera's position, field of view
and range: `getLatestResult()`, `getFiducialResults()`, `getTx()` / `getTy()`, `getTargetXDegrees()`,
`getTargetPoseCameraSpace()`, `getBotpose()`. Color and neural pipelines return no targets.

**Java files that don't compile** in the simulator (Android-only code, libraries it doesn't have, or files
that use them) are skipped, and the rest of your OpModes still load. The left panel lists what was skipped.

## Test bench

Press **Test bench** (top left). The right panel gets four tabs. The left panel still runs your OpModes.

| Tab | What it does |
|---|---|
| **Motors** | **Rev / Stop / Fwd** spin any motor or CR servo at the chosen power (30, 50 or 100 %), and **0 / 0.5 / 1** move a servo. Each row shows the power, the encoder and ticks/s. **On blocks** props the robot up so the wheels spin in the air without driving away. **Check each wheel** spins the drive wheels one by one (direction FORWARD, like the REV Hardware Client) and tells you which ones roll backward, so they need `setDirection(REVERSE)` in your code. Stop your OpMode first: while it runs, it controls the motors. |
| **Buttons** | Click a gamepad button, trigger or stick direction to hold it (click again to let go) and watch *What is moving now*. **Test every button of my TeleOp** starts the TeleOp picked on the left, puts the robot on blocks and presses every control of gamepad 1 and 2 for 0.8 s, one at a time. It lists what each one did: motor powers, servo moves, "drives forward (60 in/s)", "turns left", things that stay on after letting go (toggles) and balls taken in or shot. It also lists the controls that do nothing. The full list is saved to `reports/button_test_*.md` and copied to the clipboard. |
| **Intake** | **Drop 1 ball in the intake** puts a ball (pollen, red or blue nectar) right in the intake's mouth. **Line of 3 balls ahead** puts three balls in front of it to drive into. **Empty the robot** takes out the balls it holds (the preload fills it). Then press your intake button, or spin the intake motor in the Motors tab, and watch the count. |
| **Camera** | The live picture from the robot's camera, the same picture the code's AprilTag detection uses, with the tags found outlined, their distance and bearing. **Place tag** puts a test AprilTag (any ID) 12-96 in in front of the camera, facing it. **Remove test tags** takes them away. |

## Motors, servos and components (Robot Editor tabs)

* **Motors:** click a motor to set it up.
  * **Motor type...** picks a goBILDA Yellow Jacket or REV motor (e.g. "goBILDA 312 rpm (19.2:1)"), which sets
    **Top speed (RPM)** and **Encoder ticks/rev**. You can also type the numbers in yourself.
  * The four drive motors share one type. The editor shows the top speed as 90 % of the wheel's free speed. The
    real top speed comes out of the physics (see *Motors and servos: physics*).
  * **Spin-up time** is how long a mechanism motor (like a flywheel) takes to reach its speed at 12 V. It sets the
    inertia of what the motor turns. Leave it at the default to use an estimated flywheel / roller.
  * **Mounted: normal / reversed** is the motor's physical direction (mounted or wired backwards), separate
    from `setDirection` in your code. For drive motors, **Mirrored side** (left / right / none) says which side
    is mounted mirrored. The tab shows whether +power rolls each wheel forward or backward, so you know which
    motors your code must reverse.
  * **Max power (%)** models a weak or worn motor. Lower one drive wheel and the robot drifts, like a real
    robot with a bad motor. `setVelocity` still reaches its target if the motor is fast enough (the hub's velocity
    loop makes up for it).
* **Servos:** **Mounted normal / reversed** swaps the ends of `setPosition(0)` and `setPosition(1)`. For
  continuous servos it flips the spin. **Full travel time** is how fast a positional servo moves over the full
  0..1 range: 0.8 s by default (REV Smart Servo, 270°, on the hub's 5 V), about 0.45 s for a goBILDA super speed
  servo. **Max power** applies to CR servos.
* **Robot tab → Weight (lb):** the robot's weight (default 30). Heavier = slower to speed up, but more grip before
  the wheels slip.
* **Components:** a list of every sensor and mechanism with its type and position. Click one to edit it in the
  right panel, then click on the robot to move it there.
* The settings are saved in the robot JSON under `motor_settings` and `servo_settings` (by hardware name).

## Penalties (automatic referee)

The simulator calls the BIOBUZZ fouls it can detect (manual section 11.4). A **MINOR FOUL** gives the other
alliance 5 points and a **MAJOR FOUL** 20. They show in the EVENTS list, as **PENALTIES** in the other
alliance's score, and in the run report.

| Rule | When it is called | Penalty |
|---|---|---|
| G402 | During AUTO: taking a ball from the opponent's half, or touching an opponent robot on their half | MAJOR (once per match) |
| G403 | Motors powered during the 8 s AUTO-TELEOP transition | Warning |
| G407 | Holding 5 balls | Warning; 6+ balls or 3 times: MAJOR + yellow card |
| G408 | Holding the opponent's NECTAR | Warning; 3 times: yellow card |
| G410 | NECTAR going into a FLOWER before the last 60 s | MAJOR per NECTAR |
| G417 | Hitting the HIVE frame: faster than 30 in/s, or 3 times in 10 s | Warning; ramming: MAJOR + yellow card |
| G421 | Pinning an opponent robot against the wall or a field element for more than 3 s | MAJOR, plus another every 3 s |

Rules the manual only penalizes "if STRATEGIC" get a VERBAL WARNING first, and a foul when the robot does
what the manual lists as STRATEGIC (ramming, 6+ balls, repeating it). Human player rule G426 (NECTAR too
early) is enforced instead: the N key only enters NECTAR when it is allowed. In Sandbox the same checks
run, but nothing is scored: the event says what it *would* cost. Test pinning with **+ Dummy robot**.

## Overlays

The right column has three tabs: **Score** (or **Test bench** / **Shot tuner**), **Overlays** and **Constants**.
The **Overlays** tab (also the **Overlays** button at the top) has an on/off switch for each overlay, plus
**All on** / **All off**. The overlays are recorded into replays (and replay files), so you can switch them on
while watching a replay. With every overlay on, the app still runs at 30+ fps.

* **Distance sensor beams:** each distance sensor's beam to what it hits, with the reading (or "nothing in 78 in").
* **Camera view:** each camera's view (the Limelight too) as a pyramid, with how old the code's frame is.
* **AprilTags the code sees:** a green line and frame around every tag in the code's frame, with its distance.
* **Touch sensors pressed.**
* **Wheel push + slip:** an arrow at each wheel for the force it pushes with (mecanum wheels push at 45°).
  It turns red with "slips" when the wheel spins faster than the robot moves.
* **Robot speed arrow:** where the robot will be in 0.5 s, with its speed and turn rate.
* **IMU heading vs the real heading:** a pink arrow for where the IMU says the robot faces, against a line for
  where it really faces, with the difference.
* **Battery voltage + motor current:** above the robot. Shows the battery sag and the motors that pull current.
* **Where a ball would fly now:** while the flywheel spins, the path a ball would take at its current speed,
  and whether it would score.
* **Field tiles A1 .. F6:** the tile grid and names (A = red wall, 1 = audience wall), like `ArenaGrid`.
* **Path trail:** a line where the robot really drove (and the ghost's path in white).
* **Ghost (code's position):** a see-through robot where your code *thinks* the robot is, with how far off it is.
  * *telemetry*: read from your telemetry. It understands lines like `Robot X / Y ft: 1.6 / 2.7`,
    `Pose: 12, 30, 90`, or separate `Robot X ft` / `Robot Y ft` / `Robot Yaw rad` (or `Heading`) lines, in ft,
    in, cm, mm or m, and rad or deg (it takes the units from the caption). If the code stops printing it, the
    ghost stays at the last position, with how long ago it was said.
  * *odometry*: the Pinpoint's pose (field center frame).
  * **Telemetry X/Y from:** *A1 corner* = feet from the A (red) wall and the 1 (audience) wall, like the
    `ArenaGrid` grid; *field center* = the FTC field frame (0, 0 in the middle, like AprilTag `robotPose`).
  * Without a heading in the telemetry the ghost is a circle instead of a robot.

## Java constants (Constants tab)

The **Constants** tab lists every `static final` number and true/false in your Java code (`TURN_KP`, `MAX_TURN`,
`TAG_TIMEOUT_MS`, `EXPOSURE_MS` ...), by folder and file. **Your Java files are never changed:** the simulator
compiles a copy (in `opmodes/.java_tuned/`) with your new values. The values are kept in
`tuning/java_constants.json` until you undo them. When a value works, copy it into your code yourself.

* **- / +** change a value (Shift = 4x bigger steps). Changed values are yellow; **undo** puts one back.
* **Apply: rebuild + restart OpMode** compiles the code with the values (~2-3 s) and restarts the OpMode that
  was running. Java copies `static final` numbers into the code when it compiles, which is why it has to rebuild.
* Click a name to see where it is and how it's written:
  * `Math.toRadians(2)`: you change the 2.
  * `8.9 / 12.0`: it becomes one number.
  * A constant made from others (`TICKS_PER_REV / ...`) can't be changed; change the ones it uses.
* **Sweep this...** tries a range of values (**From**, **To**, **Values**). For each value it rebuilds the code
  and runs a test:
  * **Shoot test (TeleOp):** puts the robot at 1-5 spots 5-6 ft from its HIVE, turned 20-25° away from aiming.
    Runs the selected TeleOp and holds a control (GP2 RT by default) for some seconds.
  * **Autonomous (30 s):** runs the selected autonomous from the robot's start pose.

  The results show in the tab and are saved to `reports/sweep_<NAME>_<time>.md`. Afterwards the constant goes
  back to the value it had before the sweep.
* **Loss** (lower = better): each tested value gets one number that adds up what went wrong. It can compare
  values even when no shot scores, because a near miss counts less than a far one. The best value is marked `*`.

  | Test | Loss |
  |---|---|
  | Shoot test (per spot, averaged) | 10 per missed shot + 0.5 per inch the shot missed the opening's center by + 40 if no shot + 2 per second until the first shot + 0.1 per degree turned beyond 60° (spinning) + 0.1 per degree off aim at the end + 100 if the code crashed |
  | Autonomous | 10 per missed shot + 0.5 per inch it missed by − 6 per ball scored − 20 per HIVE tip + 100 if it crashed |

  The weights are in `LOSS` at the top of `app/const_tab.py`, if your team cares about something else.
* **Find best (3 rounds)** uses the loss to improve a constant by itself. It runs the sweep, then tests between
  the best value and its neighbours, twice more. **Use best value** sets the constant to the value with the
  lowest loss; press **Apply** in the list to use it. It never changes your Java files. Copy the value into
  your code yourself if you like it.

  | Test | Columns |
  |---|---|
  | Shoot test | shots fired, shots scored, time to the first shot, how far the robot turned, runs where it spun around (more than 270°), how far off its aim it ended |
  | Autonomous | shots, scores, HIVE tips, how far it drove, the tile it ended on, crashes |

  The sweep runs at the sim's normal speed, with the camera mode set in Test bench → Camera.

## Plugins (your own windows, tools and more)

The **Plugins** menu has add-ons you can turn on and off. Four examples come with the simulator: a driver dashboard with a
live graph, a measuring tape, a ball dropper, and a challenge route (drive through numbered rings against the clock, with
three routes and your own).

**doits** reviews your game like a chess site: `!!` brilliant, `!` great, `?!` not the best, `?` mistake, `??` blunder. The symbols
show up on the field where it happened, and the window shows your accuracy and what can be better.

* **Make a new plugin...** makes a small working plugin in `plugins/`. Change the file and press F5.
* **Add from GitHub...** adds one from the link of a public GitHub repository, and **Update GitHub plugins** gets newer versions.
* **Add a plugin...** adds one from someone else (`.py` or `.zip`). Only use plugins from people you trust: they can do
  anything on your computer.
* An error in a plugin turns only that plugin off. `run.bat --no-plugins` starts without them.

[DOCUMENTATION.md](DOCUMENTATION.md) shows step by step how to make a plugin, and how to make a Java library for your robot
code. Everything a plugin can do is in [plugins/README.md](plugins/README.md).

## Replay

Every run is recorded (about 30 pictures per simulated second, the last 20 minutes): a match, or an OpMode from
INIT on. Press **Replay** at the top to watch it again; the live simulation waits while you do.

* **Play / Pause** (Space), **Back / Next** (arrow keys) one frame, **Start** (Home), and drag the bar to jump.
* **Speed** 0.1x to 4x: slow motion shows exactly where a shot or a path goes wrong.
* The camera keys (1-5) and mouse work as usual, so you can watch from any side.
* The timer, score, telemetry and events show what they were at that moment.
* **Exit replay** (Esc) goes back to the live simulation exactly where it was.

A new recording starts with each INIT, START MATCH and Reset Field.

**Save / Open:** in the replay bar, **Save** writes the recording to one small file (`reports/replay_<time>.ftcreplay`,
usually well under 1 MB for a full match) that you can keep or send to a teammate. **Open** plays a saved replay,
even on another computer or with a different robot loaded: the file carries the robots it recorded (their
configs) along with the robots' moves, the balls, the HIVEs, the score, the telemetry and the events. Replay files
hold only numbers and text, so opening one someone sent you is safe.

**MP4:** the **MP4** button in the replay bar turns the replay into a video (`reports/replay_<time>.mp4`,
30 fps, the size of the window). It plays the replay picture by picture, so no frames are dropped even on a slow
computer; set **Speed** first (2x makes a shorter video, 0.25x a slow-motion one), place the camera, and press
**Tab** to hide the side panels for a field-only video. **Esc** cancels. It uses the `imageio-ffmpeg` package,
which `run.bat` / `run.sh` install by themselves (one ~30 MB download).

## Shot tuner

Press **Shot tuner** at the top. It checks every flywheel speed from where your robot stands, with the same
physics as the simulator (gravity, air drag, and a ball only scores when it comes in through the up cell's opening):

* **Scores at ... ticks/s, best ...**: the speeds that go in from here, and the middle of that range (the most
  forgiving one). Drag the robot around and it updates.
* **Aim:** *turn to the target* checks as if the robot turned to face the opening; *keep robot heading* uses the
  way it points now.
* **Fire test shot** launches one ball right now at the test speed (Sandbox only) and tells you if it scored.
  **Use best speed** sets the test speed to the best one.
* **Make distance table** works out the speeds for distances from 1.5 ft out (robot center to the opening,
  flat), in front of the open cell. It saves `reports/shot_table_<time>.txt`, copies it, and includes a Java
  array (`SHOT_TABLE`) you can paste into your aiming code.

The results come from the robot's launcher settings (angle, height, top speed in the Robot Editor), so measure
those on the real robot to make the table match it.

## Run reports (for fixing your code with an AI)

The simulator records every run: each shot, intake, bump into the field, crash and telemetry line.
Click **Report** in the top bar to save it. At the end of a match it is saved automatically.

* It is saved as `reports/report_<date>_<time>.md` (readable text) plus a `.json` file with the raw data.
  The `.md` text is also **copied to the clipboard**, so you can paste it straight into an AI chat (ChatGPT,
  Claude, ...) together with your OpMode code and ask *"what should I change?"*.
* **Every shot** is checked against the opening of your alliance's raised HIVE cell:
  * whether it scored;
  * if not, how far it missed (e.g. *"missed by 1.8 ft: 0.4 ft SHORT, 1.9 ft too LOW"*);
  * whether the robot aimed left or right of the target, and by how many degrees;
  * whether the ball was too slow or too fast for its launch angle (worked out with gravity and air drag), with the flywheel speed (ticks/s)
    that would have hit and the launch angles that would hit at the speed used.
* A **"What went wrong"** list at the top sums it up, e.g. *"Launch speed too low on 3 shots: flywheel ran
  ~818 ticks/s, needed ~1217"*, or *"The robot pushed against the field wall for over 1 s"*.
* The report also covers balls picked up, bumps into walls, flowers and HIVE legs, HIVE tips, OpMode errors
  (with the Java stack trace), the latest telemetry, the robot's path every 0.5 s and the robot config.
* A new recording starts when you INIT an OpMode, start a match or reset the field.

## Controls

* **Camera:** right-drag rotates, middle-drag (or Shift + right-drag) pans, wheel zooms. Keys **1-5** switch between the audience, top, red driver, blue driver and follow-robot views.
* **Gamepads:** USB / Xbox / PlayStation controllers, like the REV USB gamepad (REV-31-2983). The 1st one found
  is `gamepad1` and the 2nd is `gamepad2`. To change it, hold **Start + A** on a controller (it becomes gamepad 1)
  or **Start + B** (gamepad 2), like on the Driver Station, or pick it in the **Keys** tab. Controllers can be
  plugged in while the simulator runs. Example: drive with the keyboard (gamepad 1, F2) and shoot with one
  controller as gamepad 2 (Start + B).
  * So nothing drives the robot by itself: on Linux a PS4-style controller also shows up as its motion sensor
    and touchpad; those are skipped. A stick or trigger counts only after it has been at rest (near 0) once, so
    a stick that reads -1 (or gravity) before anyone touches it is ignored.
* **Keyboard:** it stands in for a gamepad: W/A/S/D left stick, arrow keys right stick, K=A (cross), L=B (circle),
  J=X (square), I=Y (triangle), Q/E bumpers, Z/C triggers, T/G/F/H dpad, Enter=start, Backspace=back.
  The **Keys:** button at the top (or **F2**) picks which gamepad it controls: **GP1**, **GP2**, or **Both**.
  Use **Both** to test a two-driver TeleOp alone. Example: in the Meir Shalev Main Controller, WASD drives
  (gamepad 1) and C (right trigger = R2 on gamepad 2) shoots.
* **P** pause, **Tab** hide the side panels, **F5** reload OpModes after you edit them (no restart needed).
* **Keys tab** (right column): choose the key for each gamepad control. Click a control, then press the key you
  want. It records the key exactly as this computer sends it, so it works even on a computer that mixes up the
  letters. Orange means a key is used twice, or is also a simulator key (like P = pause). **Defaults** puts
  W/A/S/D back. The keys are saved in `tuning/keys.json` (this PC only). The tab also shows which controls the
  keyboard is pressing right now.
* **Keyboard reader** (Keys tab, or **F3** to cycle): how the simulator reads the keyboard.
  * **Panda3D by position** (default): from the 3D window's key events, by where the key is on the keyboard,
    so it works with a Hebrew layout on.
  * **Panda3D by letter**: the letter each key types (for computers that mix up keys; keep English on).
  * **System direct**: asks the operating system which keys are held, every frame. Linux: from the keyboard
    device in `/dev/input`, which skips Wayland / Hyprland entirely, so no key gets lost, mixed up or stuck.
    Your user must be in the `input` group (`sudo usermod -aG input $USER`, then log out and in). Windows:
    `GetAsyncKeyState`. Keys count only while the simulator window is in front. Nothing extra to install.
    If it doesn't see the keys you press (3 presses in a row), the simulator goes back to Panda3D by position
    by itself and says so.

  The choice is saved in `tuning/keys.json` (this PC only).
* **W drives straight but the robot also spins:** the simulator tells you why after a second:
  * a gamepad stick that isn't at rest (stick drift, or a device that isn't a gamepad); switch **Gamepads: off**
    in the Keys tab;
  * or a drive motor with a lower **Max power** in the Robot Editor.

  Small stick drift (under 0.15) is ignored.
* **Robot moves by itself / can't be controlled** (seen on Linux):
  * The Keys tab lists every gamepad the simulator found, with its live stick values. Some Linux computers
    report a device that isn't a gamepad (a motion sensor, some mouse or keyboard receivers) as one. If a stick
    says MOVING while nobody touches it, press **Gamepads: off** (saved on that PC).
  * When the simulator window loses focus (clicked away, Alt-Tab), every key is let go, so a key release lost
    on the way (Wayland) can't keep the robot driving. Some desktops report the focus wrongly (it flickers, or
    keys arrive while it says "in the back"); the simulator notices and stops using it.
* **Keys mixed up on another computer** (W does nothing, A turns, buttons swapped): the simulator reads letter
  keys by their *position*, so they work with a Hebrew layout too. Some computers (some Linux setups, remote
  desktops, virtual machines, Macs) report positions wrongly. The simulator notices this after a couple of key
  presses and switches to reading the *letter* each key types (keep an English layout on). **F3** (or the button
  in the Keys tab) switches by hand, and **F4** is a key test that shows what each key press sends. If it still
  isn't right, set the keys in the **Keys tab**.
* **Overlays** opens the Overlays tab (each overlay on / off); see [Overlays](#overlays). The **Constants** tab
  changes your Java code's constants; see [Java constants](#java-constants-constants-tab).

## Writing OpModes

You can write OpModes in **Java** (your real TeamCode files) or in **Python**. Both kinds appear in the same lists.

### Java (your team's real code)

**Upload folder...** is the easiest way: pick your whole FTC project folder (the one you open in Android Studio),
its `TeamCode` folder, or any folder of `.java` files. The simulator finds the code (`TeamCode/src/main/java`),
copies every `.java` file into `opmodes/<project name>/`, compiles it, and selects your OpModes. Your project is
never changed: the build goes to the simulator's own folder. The upload stays **linked**: edit your code in
Android Studio, then press **Reload (F5)** and the simulator copies the latest version. Upload the same folder
again any time; to remove it, delete `opmodes/<project name>`.

**Your own vision processors** (a class that `implements VisionProcessor`, added to the VisionPortal next to the
AprilTag processor) get the simulated camera's frames: `init()` once, `processFrame()` for each new frame. The
frame is not sent pixel by pixel; a `Mat` carries what was measured on the simulated picture with real OpenCV.
`Core.mean(frame)` gives the average brightness, and `cvtColor` → `GaussianBlur` → `Laplacian` → `Core.meanStdDev`
gives the sharpness spread of the middle half. These are the numbers auto-brightness and lens-focus code needs.
Drawing on the preview (`onDrawFrame`, `android.graphics`) is accepted and does nothing.
`webcam.getCameraCharacteristics()` lists the camera's sizes (a global-shutter camera: 1280x800, 640x400,
320x200).

**Upload files...** picks single `.java` files instead: the OpModes plus every class they use, such as a drive
class or a constants class. They're copied into `opmodes`, compiled with `javac`, and the `@Autonomous` /
`@TeleOp` classes are selected, ready for INIT. Keep your `package org.firstinspires.ftc.teamcode;` lines as they are. Every `.java` file
in `opmodes` and its sub-folders is compiled together. Compile errors appear in the left panel, and a crash shows
the exception and the line in your code where it happened. `System.out.println` prints to the console.

What works: `LinearOpMode` and iterative `OpMode`, `@Autonomous(name, group, preselectTeleOp)`, `@TeleOp`,
`@Disabled`, `hardwareMap.get(...)` / `hardwareMap.dcMotor.get(...)` / `getAll`, `DcMotor` / `DcMotorEx`
(directions, run modes including RUN_TO_POSITION, encoders, `setVelocity`), `Servo`, `CRServo`, `IMU`
(+ `RevHubOrientationOnRobot`), `DistanceSensor`, `NormalizedColorSensor` / `ColorSensor` / `RevColorSensorV3`,
`TouchSensor`, `GoBildaPinpointDriver`, `VisionPortal` + `AprilTagProcessor` (ftcPose and robotPose), `Gamepad`
(fields and `aWasPressed()`-style helpers), `Telemetry` (items, lines, log), `ElapsedTime`, `Range`,
`LynxModule` bulk caching, and FTC Dashboard's `@Config` (ignored). Time inside the OpMode is simulation time.
`opModeIsActive()`, `sleep()` and `idle()` advance one physics step, so results are repeatable.
Not available: libraries outside the FTC SDK such as Road Runner, Pedro Pathing or FTC Dashboard's
`FtcDashboard` class. Code that uses them fails to compile with a "package does not exist" error.
The look-alike SDK classes are in `java_runtime/src`. The Java examples are `opmodes/java/ExampleRedAutoJava.java`
and `ExampleTeleOpJava.java`.

### Python

Click **Upload files...** (top of the left panel) and pick one or more `.py` files. They're copied into the
`opmodes` folder, loaded, and selected in the Autonomous / TeleOp lists, ready for INIT. If a file with the same name
already exists you're asked before it is replaced. You can also upload helper files (for example a drive class)
and import them from your OpModes with a normal `import`. You can also just put files in `opmodes` yourself and press F5. The API copies the Java FTC SDK names, so porting code is mostly a matter of syntax:

```python
from ftc import *

@Autonomous(name="My Auto", preselectTeleOp="My TeleOp")
class MyAuto(LinearOpMode):
    def runOpMode(self):
        fl = self.hardwareMap.get(DcMotor, "frontLeft")
        fl.setDirection(DcMotorSimple.Direction.REVERSE)
        dist = self.hardwareMap.get(DistanceSensor, "frontDistance")
        self.waitForStart()
        while self.opModeIsActive() and dist.getDistance(DistanceUnit.INCH) > 10:
            fl.setPower(0.5)
            ...
            self.telemetry.addData("Distance", dist.getDistance(DistanceUnit.INCH))
            self.telemetry.update()
```

Both `LinearOpMode` (`runOpMode`) and iterative `OpMode` (`init / init_loop / start / loop / stop`) are supported.
Your code runs in lock-step with the physics (one loop iteration per 1/120 s of sim time), so results are
repeatable, and pausing or speeding up the sim works with `sleep()` and `ElapsedTime`.

Available devices (names come from your robot config):

| Class | Notes |
|---|---|
| `DcMotor` / `DcMotorEx` | `setPower`, `setDirection`, `setMode` (RUN_WITHOUT/RUN_USING_ENCODER, RUN_TO_POSITION, STOP_AND_RESET_ENCODER), `setTargetPosition`, `isBusy`, `getCurrentPosition`, `setVelocity`, `getVelocity`, `setZeroPowerBehavior` |
| `Servo`, `CRServo` | `setPosition` / `setPower`, `scaleRange`, `setDirection` |
| `DistanceSensor` | `getDistance(DistanceUnit.X)`: a ray against walls, FLOWERS, HIVE legs, robots and balls (max 2 m) |
| `ColorSensor` (REV V3) | `red() green() blue() alpha() getNormalizedColors() getDistance()`: sees balls and the floor tape |
| `TouchSensor` | `isPressed()` |
| `IMU` | `resetYaw()`, `getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)`, `getRobotAngularVelocity` |
| `GoBildaPinpointDriver` | `update()`, `getPosition()` -> `Pose2D`, `setPosition(Pose2D)`, `resetPosAndIMU()` |
| `WebcamName` + `VisionPortal` + `AprilTagProcessor` | `getDetections()` -> `id`, `ftcPose.range / bearing / elevation / x / y / z / yaw` for the AprilTags under the CELLS (IDs 30-45) |
| `gamepad1` | All sticks, triggers and buttons, plus `aWasPressed()`, `dpadUpWasPressed()` and the other `...WasPressed()` / `...WasReleased()` helpers |

**Mechanisms** are added in the editor:
* **Intake:** while its motor power is > 0 it picks up balls in front of it, up to its capacity. Near a FLOWER base it pulls POLLEN out of the bottom. Negative power spits a ball out. Optional `assist_servos` (continuous servos with side wheels, like the StarterBot's corner wheels) make it `assist_reach` inches wider while they spin.
* **Launcher:** a flywheel motor plus a feeder. With a normal servo feeder, moving it past 0.5 fires one stored ball. With a continuous servo feeder (a "windmill"), a ball is fed every "feed interval" seconds while it spins. Exit speed = flywheel speed / max x "exit speed". An optional hood servo sets the angle between the min and max pitch. Each launched ball takes energy from the flywheel: its speed drops by **Flywheel drop/shot** (default 0.15 = 15 %) and the motor spins back up (a velocity loop in `setVelocity` mode recovers in about 0.2 s; a slower **Spin-up time** recovers more slowly). Firing too fast makes the next ball come out slower and fall short, like on a real robot.
* **Ball flight:** gravity plus quadratic air drag (drag grows with speed squared). The drag uses an estimated ball mass (pollen ~10 g, nectar ~20 g); change `KIND_MASS_KG` in `sim/geometry.py` if your balls weigh differently. Fast shots lose noticeably more speed than slow ones, so a long shot needs more flywheel speed than the no-drag formula says.
* **Stored balls** queue inside the robot on a ramp from the intake to the launcher. The first ball in line is the next one to fire.

The examples in `opmodes/` (Python, plus Java versions in `opmodes/java/`) show the whole flow. `Example Red Auto` uses the Pinpoint to drive under the red CELL, launches the 4 pre-loads (which tips the HIVE), and parks. `Example TeleOp` is a field-centric mecanum drive with the intake and launcher.

## Field coordinates

The units are inches, with the origin at the field center. +x points toward the blue alliance, +y away from the audience, and z is up.

The field shows the manual's tile names (Figure 9-5) outside the walls: columns **A-F** from the red wall to the
blue wall, rows **1-6** from the audience wall to the back wall. Tile A1 is the red corner at the audience
(x -72..-48, y -72..-48).
Heading 0 faces +x, and positive heading is counter-clockwise. The default starts are red (-63, 10, 0°) and blue (63, -10, 180°).

## Speed (frame rate)

The app aims for at least 30 fps. Each frame, the physics only gets the time left after drawing. If the PC can't keep up, the simulation runs in slow motion (the timer shows **SLOW 0.7x**), and the screen stays smooth. Things that keep it fast:
- Your OpMode's loop runs at 60 Hz (a real Control Hub loop takes about 10-20 ms); the physics runs at 120 Hz.
- Big CAD models are drawn with at most 60,000 triangles. Vertices closer than 0.05-0.5 in are merged, and the Robot Editor shows "drawn with N". Clicking parts in the editor still uses the full model.
- Balls lying still away from every robot skip the physics until something rolls into them.
- The robot camera's picture costs ~10 fps, so it falls back to "only while shooting" if the app drops under 30 fps (see *Real webcams*).
- Vsync is off, because on a 60 Hz screen it turns a 37 ms frame into 50 ms (20 fps).

A laptop on battery can be 2-3 times slower. With the Main Controller on a laptop with Intel Iris Xe graphics:

| | Plugged in | On battery |
|---|---|---|
| Driving | 60 fps, real time | 29 fps, 0.9x |
| Shooting (camera picture) | 58 fps, real time | 23 fps, slow motion 0.4x |

## Motors and servos: physics

Motors and servos move by physics, not by setting a speed. The numbers are goBILDA's motor spec plus estimates (marked in `sim/robot.py`).

* **DC motors** (goBILDA Yellow Jacket: 6000 rpm, 0.144 N·m and 9.2 A at stall for the bare motor; a gearbox multiplies the torque and divides the speed):
  * The torque falls in a straight line from stall to free speed (back-EMF). The hub applies power x battery voltage.
  * **BRAKE** shorts the motor when the power is 0, so it stops fast. **FLOAT** coasts.
  * `getCurrent()` gives the real current.
* **Battery:** 12.8 V with 0.07 Ω inside. It sags while motors pull current: stalled against a wall the drive pulls ~24 A and the battery drops to ~11 V. `hardwareMap.voltageSensor` reads it.
* **The hub's control modes:**
  * `RUN_USING_ENCODER` + `setVelocity`: the hub's velocity PIDF with the SDK's defaults (P 10, I 3, D 0, F 0). A flywheel overshoots ~15 % and settles in ~2 s, like the real defaults. `setVelocityPIDFCoefficients` / `setPIDFCoefficients` change the gains.
  * `RUN_USING_ENCODER` + `setPower(p)`: the hub aims for p x 85 % of the max speed.
  * `RUN_TO_POSITION`: target speed = 5 x error (ticks), capped by `setPower`, through the same velocity loop.
* **Drive:** each wheel's motor torque pushes the robot (mass from **Weight**), against rolling and roller friction.
  * A wheel that pushes harder than its tires grip (90 % of the weight on it) slips. This happens when flooring it from a stop or pushing a wall, and the encoders count the spinning wheel.
  * Full power: ~66 in/s after about 1 s, for the team robot at 30 lb.
* **Mechanism motors** spin up their load (flywheel, intake roller) by the same motor curve. A launcher's ball speed follows the flywheel's real speed. An intake only grabs while its roller really turns.
* **Servos:**
  * A position servo turns at its top speed (**Full travel time**) and slows down over the last few degrees.
  * A CR servo takes ~0.06 s to change speed and ignores powers under 0.03.
  * Code that waits too little for a servo misses, like on the real robot. The example autos wait 0.5 s for the feeder (it needs ~0.4 s to pass halfway).

## Sensors: measured, not looked up

The robot code only gets what a real sensor would measure. No sensor reads the robot's true position from the simulator. The numbers below are estimates from datasheets, not measured on real parts.

| Sensor | How it measures | What goes wrong (like on the real robot) |
|---|---|---|
| **Distance** (REV 2m, VL53L0X time-of-flight) | 13 rays across its ~25° beam hit the walls, floor, FLOWERS, HIVE legs and cells, robots and balls. Each echo = reflectance x cos(angle) / distance². The strongest group of echoes at about the same distance is the reading. | Noise ~1 % + 0.1 in, more near the limit. Dark or slanted surfaces are read shorter or not at all. A sensor mounted low sees the floor with the bottom of its beam, which cuts its range: the team robot's sensors (2 in up) read a wall to about 55 in, not 78. New reading every 33 ms. Out of range = 8190 mm. |
| **IMU** (Control Hub) | Adds up the turn rate it feels. | A small drift (~0.7°/min) and scale error (~0.4 %): a few degrees after several turns. `getRobotAngularVelocity` has the same bias and noise. |
| **Drive encoders** | Count wheel turns. | When the robot is blocked (wall, FLOWER, HIVE leg) the wheels keep turning and slip at about 45 % of the motor speed (`SLIP_SPIN`), so the encoders keep counting while the robot stands still. |
| **Pinpoint** | Its pods roll on the tiles; its own gyro gives the heading. | Follows the real ground motion (also when pushed), with a small scale error and drift. Picking the robot up and putting it down (dragging it) moves nothing: the pods are off the ground. |
| **AprilTag `robotPose`** (Java) | Worked out like the SDK: the tag as the code sees it, where the tag library says the tag is, and the camera mount from `setCameraPose`. | A wrong `setCameraPose` or missing lens calibration gives a wrong pose. The library has each tag where it is at the start of the match, so tags on a tipped HIVE give a wrong pose. Without `setCameraPose`, `robotPose` is null (like the SDK). |

The **Distance sensor beams** overlay draws each distance sensor's beam as long as its reading. Red means it has a reading; gray means "no reading".

## How the game is simulated (and what's approximate)

* Points follow Table 10-2: LEAVE 3, PARK 5 (auto and teleop), HIVE TIP 20, an element left in the up CELL 2, Bottom NECTAR 5,
  each element in an owned FLOWER 2, GARDEN 1, and the SWARM / POLLINATOR RP thresholds (16 pts, 4 and 7 tips).
* The manual only says a HIVE tips when "enough" is launched into the upward CELL. Here it tips when the CELL holds
  10 weight units (POLLEN = 1, NECTAR = 2; the 3 staged NECTAR = 6). You can change `HIVE_TIP_WEIGHT` in `sim/geometry.py`.
  When it tips, whatever was in the CELL that went down falls out.
* The FLOWER scoring volume runs from the middle ring (~4 in) to the top. Owner = the top-most NECTAR, bonus = the bottom-most NECTAR.
* The HIVE's legs are solid, and so is the bar on the floor between the two legs on each side. Robots can drive under the HIVES
  between the audience side and the back, but not sideways through a pair of legs. The bar's height (2 in) is read off a drawing;
  change `FRAME_BAR_H` in `sim/geometry.py` if yours is different. Low distance sensors can see the bar.
* Positions not given in the manual text (the exact FLOWER spots, LOADING ZONE and GARDEN edges) were measured from the manual's
  figures and are close, not CAD-exact. Ball physics is simplified: no spin, and collisions with the HIVE are approximate.
  Penalties are not simulated.

## Project layout

```
main.py              start the app
ftc.py               "from ftc import *" for your OpModes
opmodes/             your autonomous / TeleOp files (.py, and .java in any sub-folder)
java_runtime/src/    FTC SDK look-alike Java classes your Java OpModes compile against
robots/              robot config JSON files
sim/                 game logic: geometry, physics, robot, FTC hardware API, OpMode runner, match/scoring,
                     java_bridge.py (compiles and runs Java OpModes)
app/                 3D view and UI (Ursina): scene, robot view + model import, editor, camera,
                     test_bench.py, robot_camera.py (draws the robot camera's picture),
                     const_tab.py (Constants tab + sweeps)
sim/java_consts.py   finds the Java constants, compiles a copy with changed values
plugins/             add-ons with their own windows and tools (guide: plugins/README.md)
tuning/              your changed constants (java_constants.json, this PC only)
sim/tag_detect.py    AprilTag 36h11 detection on that picture (OpenCV)
```
