/*
 * SUMMARY
 * "AutoAline33" autonomous: the robot stays where it is and watches for AprilTag 32.
 * The moment the camera sees it:
 *  1. the flywheel starts spinning up (speed from the distance to the tag),
 *  2. the robot turns to face the tag (IMU turn, checked again with the camera),
 *  3. once the flywheel is at speed, the windmill fires BALLS balls, re-aiming between shots.
 * No tag = it keeps watching (nothing moves) until the period ends.
 * Uses the same camera / shooter / drive code as "Shoot 4" (TagCamera, Shooter, AutoDrive).
 * Other tag? Change TAG_IDS (e.g. {32, 33} = whichever of the two is closest).
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.shooting.Shooter;

@Autonomous(name = "AutoAline33")
public class AutoAline33 extends LinearOpMode {
  // ---- TUNE ON THE ROBOT ----
  private static final int[] TAG_IDS = {32};
  private static final int BALLS = 4;
  private static final double AIM_TOLERANCE_DEG = 1;
  private static final int AIM_TRIES = 4;
  private static final int LOOK_FRAMES = 10;     // frames averaged for every aim
  private static final long SETTLE_MS = 200;     // let the robot stop shaking before looking
  private static final double SPEED_TIMEOUT_MS = 2500;
  // ---------------------------

  private AutoDrive drive;
  private Shooter shooter;

  @Override
  public void runOpMode() {
    drive = new AutoDrive(this);
    shooter = new Shooter(this);
    shooter.tagIds = TAG_IDS;

    while (opModeInInit()) {
      double[] t = shooter.look(3);
      telemetry.addData("Camera", shooter.cameraStatus());
      telemetry.addData("Tag ids in view", shooter.idsInView());
      telemetry.addData("Tag " + TAG_IDS[0], t == null ? "not seen" : String.format("%.2f ft, %.1f deg", t[0], t[1]));
      telemetry.update();
    }

    // 1. Wait for the tag; spin up the flywheel the moment it is seen
    double[] t = null;
    while (opModeIsActive() && t == null) {
      t = shooter.look(3);
      say("Looking for tag " + TAG_IDS[0] + "...  in view: " + shooter.idsInView());
    }
    if (t == null) {
      shooter.close();
      return;
    }
    shooter.spinUp(t[0]);

    // 2. Turn to the tag (flywheel keeps speeding up meanwhile)
    double[] aimed = aim();
    if (aimed != null) shooter.spinUp(aimed[0]);

    // 3. Fire
    for (int ball = 1; ball <= BALLS && opModeIsActive(); ball++) {
      double[] check = shooter.look(5); // a shot can nudge the robot
      if (check != null && Math.abs(check[1]) > AIM_TOLERANCE_DEG) {
        check = aim();
        if (check != null) shooter.spinUp(check[0]);
      }
      say(String.format("Ball %d of %d: speed %.0f / %.0f", ball, BALLS, shooter.velocity(), shooter.target()));
      shooter.waitAtSpeed(SPEED_TIMEOUT_MS);
      shooter.feed(Shooter.FEED_DEG);
    }
    shooter.stop();
    say("Done");
    shooter.close();
  }

  /** Look, turn by the error with the IMU, repeat until on target. Returns the last {ft, deg}. */
  private double[] aim() {
    for (int i = 0; i < AIM_TRIES && opModeIsActive(); i++) {
      double[] t = shooter.look(LOOK_FRAMES);
      if (t == null || Math.abs(t[1]) < AIM_TOLERANCE_DEG) return t;
      say(String.format("Aiming: %.2f ft, error %.1f deg", t[0], t[1]));
      drive.turnDegrees(t[1]); // + = tag to the left = turn left
      sleep(SETTLE_MS);
    }
    return shooter.look(LOOK_FRAMES);
  }

  private void say(String s) {
    telemetry.addData("Step", s);
    telemetry.addData("Flywheel ticks/s", "%.0f / %.0f", shooter.velocity(), shooter.target());
    telemetry.update();
  }
}
