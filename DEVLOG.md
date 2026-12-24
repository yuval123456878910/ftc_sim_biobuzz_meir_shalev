# Dev log: BIOBUZZ FTC Simulator

New features, newest last. Times are local and match the git history.

## Before Dec 12, 17:08: the starting point (`start`)

At this point the project was a 3D BIOBUZZ field in Python and Ursina, with:
- a mecanum or tank robot with physics;
- Java and Python OpModes, plus upload of team code;
- a Robot Editor;
- sensors: distance, color, touch, IMU, Pinpoint and webcam/AprilTags;
- a simulated Limelight 3A;
- balls, HIVEs and match scoring.

---

## Saturday, Dec 12

### 1. Run reports, editor tabs, more realistic physics (19:53)
- **Run reports.** The **Report** button saves `reports/*.md` and `.json`, and so does the end of a match. The Markdown is also copied to the clipboard, ready to paste into an AI chat.
  - Every shot is judged against the HIVE cell opening: how far it missed (ft), short or long, left or right, high or low, and the aim error.
  - The report also gives the launch speed and flywheel ticks/s that would have scored.
- **Robot Editor tabs: Robot, Motors, Servos, Components.**
  - Motors: type presets (goBILDA, REV), top RPM, ticks/rev, spin-up, reversed mounting, mirrored side, max power %.
  - Servos: mounting, travel time, power.
- **Physics:**
  - Balls slow down from air drag.
  - The flywheel loses speed with every shot (`shot_slowdown`, 15 % by default).
  - Stored balls line up on a ramp inside the robot, from the intake to the launcher.
- **Real-time sim.** The sim catches up on slow frames to keep real time, and shows "SLOW 0.7x" when the PC can't keep up.
- **`.gitignore`** for Python caches, compiled Java, local links and reports.

### 2. Fix: stored balls floating above the robot (19:59)
- Resetting the robot reuses the balls it was holding instead of creating new ones.
- Balls stay low in the robot, even when the launcher is mounted on top.
- Held balls follow the robot while the sim is paused or in the editor.

### 3. The simulator opens with the Meir Shalev robot (20:00)
`main.py` and `run.bat` open `robots/meir_shalev.json` by default. If that file is missing, they open the default robot.

### 4. Automatic referee (20:09)
Calls the BIOBUZZ fouls the sim can detect (manual section 11.4):

| Rule | Foul |
|---|---|
| G402 | AUTO interference |
| G403 | Moving during the transition |
| G407 | Holding more than 4 balls |
| G408 | Opponent NECTAR |
| G410 | NECTAR in a FLOWER too early |
| G417 | Ramming the HIVE |
| G421 | Pinning |

A MINOR foul gives the other alliance 5 points and a MAJOR foul gives 20. Fouls appear in the events, the score (PENALTIES) and the run report. In Sandbox the same checks run, but nothing is scored.

### 5. A–F / 1–6 tile labels around the field (21:06)
The labels follow the manual's Figure 9-5: A1 is the red corner at the audience.

### 6. "Webcam 1" on the Meir Shalev robot (21:11)
The team's `Qr` OpMode needs a camera called "Webcam 1".

### 7. Launcher matched to the team's `Aiming.java` (21:17–21:25)
- Launch angle set to 55°.
- Exit speed set to **793.8 in/s**, which is what `Aiming.java` gives at 2800 ticks/s.
- Launch height set to **4.33 in** (`LAUNCH_HEIGHT` = 0.3608 ft).

---

## Sunday, Dec 13

### 8. Self-installing launchers (15:12–15:26)
- `run.bat` (Windows) and `run.sh` (Linux, macOS, Git Bash) download uv, a private Python 3.13 and all requirements into `.tools/` and `venv/` on the first run. **No Python install needed.**
- They reinstall automatically when `requirements.txt` changes.
- Report copying works on Linux and macOS too.

### 9. Random legal start position (16:40)
**START MATCH** can put each robot at a random spot that follows G304:
- on its own side;
- back against a wall, facing straight away from it;
- not in its LOADING ZONE, the GARDEN or near a FLOWER;
- not overlapping another robot.

New buttons: **Start: random / fixed** and **New random start**.

### 10. Replay and Shot tuner (17:06)
- **Replay.** Every run is recorded: the last 20 minutes, at 30 frames per second of sim time.
  - Play, slow down (0.1x–4x), step frame by frame and scrub, all without touching the live sim.
  - **Save / Open** `.ftcreplay` files. They store the recorded robots' configs too.
- **Shot tuner.** Finds the flywheel speeds that score from the robot's current spot, using the sim's physics, and fires test shots.
  - It builds a distance → ticks/s table.
  - The table is saved, copied, and given as a Java `SHOT_TABLE` array.

### 11. MP4 export (17:15)
The **MP4** button turns a replay into an H.264 video (30 fps, at the speed you choose). No frames are dropped. **Tab** hides the side panels for a field-only video.

### 12. Overlays (18:25)
The **Overlays** menu (it replaced "Sensors") can draw:
- **Sensors:**
  - distance beams with their readings;
  - each camera's view, with the AprilTags it sees;
  - touch presses.
- **Path trail:** where the robot drove.
- **Ghost robot:** where *the code thinks* the robot is.
  - The pose comes from the telemetry or the Pinpoint.
  - The label shows how far off the code is, in feet and degrees.
  - Works in A1-corner or field-center coordinates.

Overlays are recorded into replays and replay files.

### 13. Real goBILDA camera models (evening)
- **Camera Model** in Robot Editor → Components:

  | Model | FPS | Shutter | Default exposure |
  |---|---|---|---|
  | goBILDA rolling 30fps (Sony IMX179) | 30 | rolling | 15 ms |
  | goBILDA global 100fps | 100 | global | 4 ms |
  | ideal | the old instant camera | none | none |

- A real camera:
  - gets a new picture only every 1/fps seconds;
  - delivers it ~20–50 ms late (exposure plus AprilTag processing);
  - **blurs** while the robot turns or drives, and a tag that's too smeared isn't detected;
  - with a **rolling shutter**, gives a turning robot a shifted bearing and a skewed tag yaw.
- Tested: the rolling camera starts losing tags at about 45°/s of turning. The global camera keeps them up to about 90°/s.
- **Camera controls for Java code:** `ExposureControl`, `GainControl`, `FocusControl`, `WhiteBalanceControl`, `PtzControl` and `getFps()`.
  - A manual exposure set by the code controls the blur.
  - Because of this, `CameraTarget.java` and the "Main Controller" TeleOp compile in the sim again; before, they were skipped.
- The overlay's camera label shows how old the frame is and how many tags blur hid.
- **Meir Shalev robot:** Webcam 1 (goBILDA rolling 30fps) **replaces the Limelight**, in the same spot: back of the robot, 11 in up, tilted 15°.

---

## Monday, Dec 14

### 14. Test bench, and tags found in the real camera picture
- **Test bench** mode (top left), with four tabs:
  - **Motors:**
    - Spin any motor or servo by hand.
    - **On blocks:** the wheels spin in the air and the robot stays put.
    - **Check each wheel:** tells you which wheels roll backward and need `setDirection(REVERSE)`.
  - **Buttons:**
    - Click gamepad controls to hold them.
    - **Test every button of my TeleOp** presses all 48 controls of both gamepads one by one, on blocks, and lists what each one moved. The list is saved and copied.
  - **Intake:** drop balls right in the intake, or a line of 3 ahead, and empty the robot.
  - **Camera:**
    - The live picture from the robot's camera, with the tags found in it.
    - Place test AprilTags (any ID, 12-96 in away) in front of the camera.
- **AprilTags are found in the camera's picture.**
  - The sim draws what the mounted camera sees (position, yaw, pitch, FOV, 640x480).
  - The picture gets blur from the exposure and rolling-shutter skew.
  - OpenCV finds the tags and solves their pose from the corners, like the VisionPortal.
  - The HIVE tags are now real 36h11 codes.
  - A "by geometry (faster)" switch is there for slow PCs.
- Tested with the Main Controller:
  - It finds tag 38 at 4.6 ft from the picture.
  - Sticks drive, strafe and turn the right way.
  - GP2 A/LB run the intake, RB the windmill, RT the shooter.
- New requirement: `opencv-python`.

### 15. Camera picture only while shooting
- The robot camera's picture is drawn only while a launcher's flywheel runs. The rest of the time the fast geometric tag check is used, so driving around is no longer slowed down.
- While the picture is used, the sim slows down instead of skipping camera frames. Before, on a slow PC the camera got about 6 pictures a second instead of 30, and the Main Controller's auto-aim spun 160° away. Now it locks onto the tag.
- Test bench → Camera → **Tags**: picture while shooting (default), picture always, or geometry only (fastest).

### 16. 30+ fps
- Each frame, the physics gets only the time left after drawing, so the screen stays at 30+ fps. A PC that is too slow gets slow motion (SLOW 0.7x) instead of a low frame rate.
- The OpMode loop now runs at 60 Hz instead of 120. The Java OpMode waited for every 1/120 s step, and a slow frame then had to catch up on more steps.
- The team robot's CAD model (335,000 triangles) is drawn with 49,000. It looks the same; clicking parts in the editor still uses the full model.
- Balls lying still, HUD text and balls that didn't move are no longer redone every frame, and Ursina no longer updates 1,000+ fixed parts and shader values per frame.
- Vsync off.
- Main Controller, plugged in: 60 fps driving and 58 fps shooting, at real time. On battery it was 4-8 fps; now 29 fps driving and 23 fps shooting.


### 17. Lens focus, FOV and calibration, like the team's real camera
- Webcam 1 on the team robot is now the **Global Shutter 100 FPS** camera (OV9782).
- Its lens comes from goBILDA's calibration file:
  - at 640x480 the FOV is 60.8°, not 70°;
  - the optical center is 31 px right of and 17 px above the middle.
- **Focus (in):** the lens is focused by hand, so tags away from that distance blur and far ones are lost.
  - Test bench → Camera has Lens focus −/+ to focus while watching the picture.
  - `FocusControl` says "not supported", like a manual lens.
- **Calibration installed / not installed:**
  - This camera isn't in the SDK's built-in list.
  - Without goBILDA's calibration file (or `setLensIntrinsics`), your code's distance reads about 6 % long and the bearing is about 3° off. Your Main Controller now reads 4.87 ft for a tag 4.6 ft away.
  - `setLensIntrinsics` now works in Java and Python.
- Test bench → Camera shows what the code gets next to the real distance and bearing.
- At most 30 pictures a second are searched for tags, even with the 100 fps camera.

### 18. Focus blur you can see, exposure and gain noise
- The Test bench picture now blurs the whole picture by distance, so a badly focused lens is plain to see. The code's pictures while shooting still blur only the tags (same result, faster).
- **Exposure x gain = brightness.** Too bright clips to white; too dark loses the tags. Gain adds grain.
- `setGain` from your code now reaches the camera (Java and Python). Before, it did nothing.
- The Test bench shows exposure, gain and "normal / too BRIGHT / too DARK, grainy".
- The team's 6 ms + gain 250 makes a bright, grainy picture; tags are still found. A lens focused at 8 in loses all of them.
- The team robot's Webcam 1 is now focused at 14 in by default, out of focus like the team reports: at 4-6 ft its Main Controller finds a tag only now and then (16 in: only the nearest tag; 12 in or less: none; 24-48 in: all). Set Focus (in) to 48 to fix it.


### 19. Sensors measure, they don't look things up
- **Distance sensor:** before, one perfect ray, exact to the last digit, out to 78 in. Now it works like a REV 2m (VL53L0X): a ~25° beam of 13 rays, echoes that depend on how far, how slanted and how bright the surface is, noise, and a new reading every 33 ms. It also sees the HIVE cells now.
  - The team's sensors are 2 in above the floor. The bottom of the beam hits the floor, so a wall reads to about 55 in.
  - The team's Wall Distance Test reads 3.1 in at 3.1 in, 28.0 in at 27.1 in, and "no reading" at 63 in.
- **IMU:** before, the exact heading. Now it adds up the turn rate with drift (~0.7°/min) and scale error: 3.9° off after 3.6 turns.
- **Encoders:** before, they only counted what the robot really moved. Now blocked wheels slip: backing into a wall for 2 s counts 53 in while the robot moves 3 in.
- **Pinpoint:** before, the true pose. Now its pods add up the ground motion, with its own gyro for heading. Dragging the robot doesn't move it.
- **AprilTag robotPose (Java):** before, the robot's TRUE position (a cheat that Qr.java's localization got for free). Now worked out from the detected tag, the tag library and `setCameraPose`, like the SDK.
  - With the right camera mount and calibration it is exact.
  - Without calibration it is ~4 in off. With a wrong `setCameraPose` it is 7-20 in and up to 17° off.
- The Sensors overlay shows each distance sensor's real reading.
- **Camera picture all the time** (default *picture always (30+ fps)*). Your code's tags come from the real picture, not geometry: 46-48 fps here, 44-45 while shooting.
  - If the app drops under 30 fps or into slow motion for 3 s, it falls back to "picture while shooting" for 30 s, then tries again. Each further fallback lasts twice as long, up to 10 min.
- Test bench → Lens focus has a 14 in step (the team robot's focus).

### 20. Motors and servos by physics
- **DC motor model** from goBILDA's Yellow Jacket spec: a torque line from stall to free speed, current, BRAKE vs FLOAT. Before, motors jumped toward a set speed.
- **Battery** 12.8 V that sags with current; `VoltageSensor` and `getCurrent()` read the real values.
- **The hub's controllers:** `setVelocity` runs the SDK's default PIDF (P 10, I 3). The flywheel overshoots ~15 % and settles in ~2 s; before, it was exact at once. `RUN_TO_POSITION` and `RUN_USING_ENCODER` + `setPower` work like the hub. `setVelocityPIDFCoefficients` works.
- **Drive by wheel forces:** robot weight (new **Weight (lb)** field, default 30), tire grip and rolling friction. Wheels slip when they push harder than they grip; this replaces the fixed 45 % slip from item 19.
  - The team robot reaches ~66 in/s at full power in ~1 s.
  - Stalled on a wall it pulls 24 A and the battery drops to 11.2 V.
- **Servos:** position servos take 0.8 s for the full range by default (REV Smart Servo), not 0.29 s, and slow down near the target. CR servos ramp and have a deadband.
- The example autos (Python and Java) now wait 0.5 s for the feeder servo. With that they tip the HIVE again (37 points).
- The team's Parking Red finds the robot with the wall sensors during INIT and drives its route.

### 21. Constants tab, sweeps, and an Overlays tab
- **Right column tabs:** Score (or Test bench / Shot tuner), Overlays, Constants.
- **Constants tab:**
  - Every `static final` number / boolean in the Java code (114 in opmodes/), editable with - / +.
  - The simulator compiles a copy with the new values in `opmodes/.java_tuned/`. The team's files are never changed.
  - Values are kept in `tuning/java_constants.json` (git-ignored).
- **Sweep:**
  - For each value: rebuild, then a Shoot test (TeleOp at 1-5 spots near the HIVE, holding GP2 RT) or the 30 s autonomous.
  - Table in the tab and in `reports/sweep_*.md`.
  - First run, MAX_TURN 0.6 vs 0.3 on Main Controller: the robot turned 179° vs 88° and ended 159° vs 68° off its aim. This is the spin from losing the tag while turning fast.
- **Overlays tab:** one switch per overlay. New ones:
  - wheel push + slip;
  - speed arrow;
  - IMU vs the real heading;
  - battery + motor current;
  - predicted shot path (result from the Shot tuner's flight);
  - field tiles A1-F6.
- **fps:**
  - The grid is built once.
  - Hidden lines are no longer rebuilt every frame.
  - Changing label numbers update 10x a second.
  - All overlays on: 33-37 fps with the picture camera. None: 45-49.

### 22. For any FTC team
- **Robot from the team's code** (`sim/robot_maker.py`): device names, types and motor directions from the code; wheels, intake and shooter from the names. Offered after an upload, or Robot > Make a robot from my code.
- **Robot menu:** all robots in `robots/`; the last one used opens next time (`tuning/settings.json`), the first time the default robot.
- **SDK:** 56 of FIRST's 65 sample OpModes compile (30 before). New: BNO055IMU, SparkFun OTOS, FTC Dashboard, `blackboard`, trigger edges, LEDs, Blinkin, sounds, color-blob processors (empty results), switchable cameras.
- **Libraries:** `.jar` / `.aar` files in `java_libs/`. File > Upload library... adds them; missing ones are named, and taken from the Gradle cache with what they need (`sim/libraries.py`).

### 23. Plugins
- **`plugins/`**: Python add-ons with a `setup(sim)` function. They can add windows, mouse tools, field drawings, 3D objects, menu entries, keys, saved values and event functions (`app/plugins.py`, `app/plugin_window.py`).
- **Menus:** Plugins (on / off, add, make a new one, errors) and Tools. F5 also reloads changed plugins.
- **Safety:** off until turned on, a question before the first time, an error turns off only that plugin, `--no-plugins`.

### 24. Solid HIVE bars and a challenge route
- **HIVE frame:** the floor bar between the two legs of each side is solid for robots, balls and distance sensors (`FRAME_BARS`). Before, a robot could drive sideways between the legs.
- **`plugins/example_challenge.py`**: a timed route through rings, +2 s per bump, best times, own routes. New plugin event: `contact`.
- **Overlays:** separate lines are no longer joined by extra lines (`_set_lines`).

### 25. Plugins from GitHub
- **`app/plugin_github.py`**: downloads a public repository from a link (repository, folder or file) and finds the plugins in it. Updates only when asked, with a question for each one.
- New code always has to be trusted again, and can't use the name of an example plugin.

### 26. doits, a game review with chess symbols
- **`plugins/doits.py`**: rates every shot, pickup, bump, foul and wasted time (`!!` `!` `ok` `?!` `?` `??`), gives an accuracy in %, and lists what can be better, the most expensive problem first. Uses the shot diagnosis of `sim/report.py`.
- The limits (what is a far shot, a hard bump, standing still) are chosen by feel; they are at the top of the file.

---

## Team code (FTC-Meir-Shalev), written by the team

- **Parking autonomous** ("Parking Red" / "Parking Blue"):
  - During INIT, the wall distance sensors find the robot's X / Y (`WallPosition`).
  - The robot drives to the nearest waypoint, then follows the safe chain F6 – F4 – F2 – B2 – B4 – B6 past the HIVEs. Blue parks at F2, red at B6.
  - On gamepad 1, the dpad tells the code which way the robot faces, and X / B switch the alliance.
  - If both sensors have no reading, the robot doesn't move.
- **CameraTarget** replaces LimelightTarget. It reads the target AprilTag from the goBILDA USB camera ("Webcam 1") with VisionPortal.
  - It sets a short exposure (6 ms) and high gain to cut motion blur.
  - If a frame misses the tag, it keeps the last target for 1 s.
- **"Main Controller" TeleOp** aims with the camera. The tag's distance goes into `Aiming` to pick the flywheel speed, and the robot turns toward the tag before feeding. Without a tag, it uses a fallback distance.
