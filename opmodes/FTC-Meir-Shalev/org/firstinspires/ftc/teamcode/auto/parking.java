/*
 * SUMMARY
 * Autonomous "Parking": from anywhere near the walls, drives to the alliance's parking spot
 * without going through the hives in the middle of the field.
 *  1. During INIT the wall sensors give the robot's X / Y (WallPosition).
 *  2. The robot drives to the NEAREST waypoint.
 *  3. Then it walks the safe chain  F6 - F4 - F2 - B2 - B4 - B6  to its spot
 *     (columns b and f pass beside the hives; the only crossing is row 2, below them).
 *     Blue parks at F2, red parks at B6.
 * During INIT on gamepad 1:  X = blue, B = red.
 * Place the robot square to the walls, facing START_HEADING (default: the "1" wall),
 * within 2 m of the front and left walls. If a sensor has no reading, dpad left/right
 * picks the start waypoint by hand and the robot must stand on it.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.arina.ArenaGrid;
import org.firstinspires.ftc.teamcode.sensors.WallDistance;

@Autonomous(name = "Parking")
public class parking extends LinearOpMode {
  // Safe chain: each waypoint can drive straight to its neighbor
  static final float[][] CHAIN = { // also used by ShootAuto
      ArenaGrid.F6, ArenaGrid.F4, ArenaGrid.F2, ArenaGrid.B2, ArenaGrid.B4, ArenaGrid.B6};
  private static final String[] NAMES = {"F6", "F4", "F2", "B2", "B4", "B6"};
  static final int BLUE_PARK = 2; // F2
  static final int RED_PARK = 5;  // B6

  /** Direction the robot faces at the start (grid degrees: 0 = g, 90 = 7, 180 = a, -90 = 1). */
  static final double START_HEADING = -90;
  /** Set true if the robot turns the wrong way (the grid is mirrored). */
  static final boolean FLIP_TURNS = false; // also used by ShootAuto
  /** Closer than this to a waypoint = already on it. */
  private static final double ON_WAYPOINT_FT = 0.25;

  private AutoDrive drive;
  private double heading = START_HEADING; // direction the robot faces now

  @Override
  public void runOpMode() {
    drive = new AutoDrive(this);
    WallDistance walls = new WallDistance(hardwareMap);
    boolean blue = true;
    int start = 0;
    float[] pos = null;
    boolean dpadWasPressed = false;

    // Before START: choose color, find the robot with the wall sensors
    while (opModeInInit()) {
      if (gamepad1.x) blue = true;
      if (gamepad1.b) blue = false;

      pos = WallPosition.fromWalls(walls.frontFt(), walls.leftFt(), START_HEADING, FLIP_TURNS);
      if (pos != null) {
        start = nearest(pos);
      } else {
        // No wall reading: pick the start waypoint by hand
        boolean dpad = gamepad1.dpad_left || gamepad1.dpad_right;
        if (dpad && !dpadWasPressed) {
          start = (start + (gamepad1.dpad_right ? 1 : CHAIN.length - 1)) % CHAIN.length;
        }
        dpadWasPressed = dpad;
      }

      telemetry.addData("Alliance", blue ? "BLUE" : "RED");
      telemetry.addData("Robot X / Y ft", pos == null
          ? "no wall reading - dpad picks start" : String.format("%.2f / %.2f", pos[0], pos[1]));
      telemetry.addData("Route", routeText(start, blue ? BLUE_PARK : RED_PARK));
      telemetry.addLine("X = blue, B = red");
      telemetry.update();
    }

    // 1. Drive to the nearest waypoint (skip if already on it)
    if (pos != null && AutoDrive.distanceFt(pos, CHAIN[start]) > ON_WAYPOINT_FT) {
      goTo(pos, CHAIN[start]);
    }

    // 2. Walk along the chain, one neighbor at a time
    int park = blue ? BLUE_PARK : RED_PARK;
    int step = park > start ? 1 : -1;
    for (int i = start; i != park && opModeIsActive(); i += step) {
      telemetry.addData("Driving", NAMES[i] + " -> " + NAMES[i + step]);
      telemetry.update();
      goTo(CHAIN[i], CHAIN[i + step]);
    }
  }

  /** Turn to face "to", then drive straight to it. */
  private void goTo(float[] from, float[] to) {
    double legHeading = Math.toDegrees(Math.atan2(to[1] - from[1], to[0] - from[0]));
    double turn = AutoDrive.angleDiff(legHeading, heading);
    if (Math.abs(turn) > 1) {
      drive.turnDegrees(FLIP_TURNS ? -turn : turn);
    }
    drive.driveFeet(AutoDrive.distanceFt(from, to));
    heading = legHeading;
  }

  /** Index of the chain waypoint closest to pos. */
  private static int nearest(float[] pos) {
    int best = 0;
    for (int i = 1; i < CHAIN.length; i++) {
      if (AutoDrive.distanceFt(pos, CHAIN[i]) < AutoDrive.distanceFt(pos, CHAIN[best])) {
        best = i;
      }
    }
    return best;
  }

  /** e.g. "B4 -> B2 -> F2" */
  private static String routeText(int start, int park) {
    StringBuilder s = new StringBuilder(NAMES[start]);
    int step = park > start ? 1 : -1;
    for (int i = start; i != park; i += step) {
      s.append(" -> ").append(NAMES[i + step]);
    }
    return start == park ? s + " (already parked)" : s.toString();
  }
}
