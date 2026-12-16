/*
 * SUMMARY
 * "Tag Tuner": shows WHY AprilTags are not seen, and tunes the camera live.
 * See the camera LIVE on a Mac: connect the Mac to the robot's Wi-Fi and run ./see-camera.sh
 * from the project folder. Every tag it finds gets an outline + its id drawn on it.
 * (Or, on the Driver Station, open "Camera Stream" from the 3-dot menu during INIT.)
 * Picture BLURRY? That is not the resolution (it is already the camera's biggest, 1280x800):
 * the lens is out of focus. Hold a tag (or any printed text) still in the yellow box at the
 * distance you shoot from, then twist the lens SLOWLY while watching the big FOCUS number
 * on the live picture. Highest number = sharp. Went past it? Twist back to near "best".
 * X = reset "best". (Some lenses have a small lock screw or ring: loosen it first.)
 * Still blurry at the best focus? Peel off the clear protective film / clean the lens.
 * Gamepad 1:  A                  = brightness mode: OUR AUTO -> MANUAL -> CAMERA AUTO
 *             dpad up / down     = exposure +0.5 / -0.5 ms   (switches to MANUAL)
 *             dpad right / left  = gain up / down            (switches to MANUAL)
 *             R1 / L1 (bumpers)  = decimation +1 / -1
 *             B                  = measure the lens (see 1. below)
 *             X                  = reset the "best" focus number
 * Every tag in view is listed: id, margin (how sure, 30+ is solid), floor distance and the aim
 * error from the shooter. Then, once:
 *  1. Tag exactly TagCamera.CALIBRATE_DISTANCE_IN (48 in) from the lens, near the middle of
 *     the picture. Press B and copy the field of view it shows into CAMERA_HFOV_DEG.
 *     Then set TAG_ABOVE_CAMERA_IN (the camera looks up at the tag).
 *  2. Move the tag to the RIGHT of the camera: the error must go NEGATIVE.
 *     If it goes positive, set TagCamera.CAMERA_UPSIDE_DOWN = true.
 * OUR AUTO is what the robot uses in matches; MANUAL / CAMERA AUTO are only to compare.
 */
package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Tag Tuner", group = "Test")
public class TagTuner extends LinearOpMode {
  private static final String[] MODES = {"OUR AUTO (short exposure, auto gain)", "MANUAL",
      "CAMERA AUTO (long exposure = blur, just to compare)"};

  @Override
  public void runOpMode() {
    TagCamera camera = new TagCamera(hardwareMap, true); // live picture on, for ./see-camera.sh
    camera.measureFocus(true); // FOCUS number drawn on the live picture
    double exposureMs = TagCamera.EXPOSURE_MS;
    int gain = TagCamera.GAIN;
    int decimation = TagCamera.DECIMATION;
    int mode = 0;               // index in MODES
    boolean needApply = false;  // send the MANUAL values to the camera
    String lens = "press B with a tag at " + TagCamera.CALIBRATE_DISTANCE_IN + " in";

    while (opModeInInit() || opModeIsActive()) {
      camera.update(); // runs our auto brightness when that mode is on

      if (gamepad1.aWasPressed()) {
        mode = (mode + 1) % MODES.length;
        camera.setAutoBrightness(mode == 0);
        if (mode == 1) { // start manual from what auto had found
          exposureMs = camera.exposureMs() > 0 ? camera.exposureMs() : exposureMs;
          gain = camera.gain() >= 0 ? camera.gain() : gain;
          needApply = true;
        }
        if (mode == 2) camera.setAutoExposure();
      }
      int gainStep = Math.max(1, (camera.maxGain() - camera.minGain()) / 20);
      boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
      boolean more = gamepad1.dpadRightWasPressed(), less = gamepad1.dpadLeftWasPressed();
      if (up || down || more || less) {
        if (mode != 1) { // any dpad = manual, starting from the current values
          mode = 1;
          camera.setAutoBrightness(false);
          exposureMs = camera.exposureMs() > 0 ? camera.exposureMs() : exposureMs;
          gain = camera.gain() >= 0 ? camera.gain() : gain;
        }
        if (up) exposureMs += 0.5;
        if (down) exposureMs = Math.max(0.5, exposureMs - 0.5);
        if (more) gain = Math.min(camera.maxGain(), gain + gainStep);
        if (less) gain = Math.max(camera.minGain(), gain - gainStep);
        needApply = true;
      }
      if (needApply && camera.setExposure(exposureMs, gain)) needApply = false;

      if (gamepad1.rightBumperWasPressed()) decimation = Math.min(4, decimation + 1);
      if (gamepad1.leftBumperWasPressed()) decimation = Math.max(1, decimation - 1);
      camera.setDecimation(decimation);

      if (gamepad1.xWasPressed()) camera.resetBestFocus();

      AprilTagDetection closest = camera.best(new int[] {});
      if (gamepad1.bWasPressed()) {
        double hfov = closest == null ? -1 : camera.hfovFor(closest.ftcPose.range);
        lens = closest == null ? "no tag in view - try again"
            : hfov < 0 ? "set CAMERA_HFOV_DEG above 0 first"
            : String.format("tag %d at %.1f in -> set CAMERA_HFOV_DEG = %.1f",
                closest.id, closest.ftcPose.range, hfov);
      }

      telemetry.addData("Camera", camera.status());
      telemetry.addData("Camera sizes", camera.allSizes() + "  (biggest = sharpest possible)");
      telemetry.addData("Lens", camera.lensText());
      telemetry.addData("Focus (X = reset best)", "%.0f   best %.0f   (higher = sharper)",
          camera.focus(), camera.bestFocus());
      telemetry.addData("Mode (A)", MODES[mode]);
      telemetry.addData("Exposure", camera.exposureText());
      telemetry.addData("Decimation (R1/L1)", decimation);
      telemetry.addData("Lens (B)", lens);
      telemetry.addLine();

      int n = 0;
      for (AprilTagDetection d : camera.detections()) {
        n++;
        double[] t = TagCamera.target(d);
        telemetry.addData("Tag " + d.id, t == null
            ? String.format("margin %.0f, no distance (not in the tag library)", d.decisionMargin)
            : String.format("margin %.0f  floor %.2f ft  error %+.1f deg  (line %.1f in)",
                d.decisionMargin, t[0], t[1], d.ftcPose.range));
      }
      if (n == 0) {
        telemetry.addLine(camera.streaming()
            ? "No tags. Look at the live picture: tag in it? sharp? too dark / too white?"
            : "Waiting for the camera...");
      }
      telemetry.addLine();
      telemetry.addLine("Tag to the RIGHT -> error must be NEGATIVE (else CAMERA_UPSIDE_DOWN)");
      telemetry.update();
    }
    camera.close();
  }
}
