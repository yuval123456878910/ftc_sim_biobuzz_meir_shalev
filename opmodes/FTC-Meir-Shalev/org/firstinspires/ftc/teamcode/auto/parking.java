/*
 * SUMMARY
 * Autonomous "Parking": from anywhere near the walls, drives to the alliance's parking spot
 * without going through the hives in the middle of the field.
 *  1. During INIT the wall sensors give the robot's X / Y (WallPosition).
 *  2. The robot drives to the NEAREST waypoint.
 *  3. Then it walks the safe chain  F6 - F4 - F2 - B2 - B4 - B6  to its spot
 *     (columns b and f pass beside the hives; the only crossing is row 2, below them).
 *     Blue parks at F2, red parks at B6.
 * Alliance: "Parking Red" / "Parking Blue" (ParkingRed.java / ParkingBlue.java) pick the
 * starting color; during INIT gamepad 1 can switch it: X = blue, B = red.
 * This class is their shared code.
 * Place the robot square to the walls, within 2 m of the wall in front and the wall on its left.
 * During INIT tell the code which way the robot faces with the gamepad 1 dpad, as seen
 * from the audience: up = away from audience (row 6), down = toward audience (row 1),
 * right = blue wall (column F), left = red wall (column A).
 * Rule G304: the robot starts touching a wall, so ONE sensor with no reading is fine:
 * the opposite side is touching (WallPosition). Make sure that's really true!
 * SAFETY: if BOTH sensors have no reading, it does NOT move (it would be
 * driving blind and could hit a hive). The Driver Station says so during INIT.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.arina.ArenaGrid;
import org.firstinspires.ftc.teamcode.sensors.WallDistance;

public abstract class parking extends LinearOpMode {
  // Safe chain: each waypoint can drive straight to its neighbor
  static final float[][] CHAIN = { // also used by ShootAuto
      ArenaGrid.F6, ArenaGrid.F4, ArenaGrid.F2, ArenaGrid.B2, ArenaGrid.B4, ArenaGrid.B6};
  private static final String[] NAMES = {"F6", "F4", "F2", "B2", "B4", "B6"};
  static final int BLUE_PARK = 2; // F2
  static final int RED_PARK = 5;  // B6

  /** Set true if the robot turns the wrong way (the grid is mirrored). */
  static final boolean FLIP_TURNS = false; // also used by ShootAuto
  /** Closer than this to a waypoint = already on it. */
  private static final double ON_WAYPOINT_FT = 0.25;

  /** Starting alliance: true = blue, false = red. X / B in INIT can still switch it. */
  protected abstract boolean isBlue();

  private AutoDrive drive;
  private double heading = -90; // direction the robot faces (grid degrees: 0 = F side, 90 = row 6)

  @Override
  public void runOpMode() {
    drive = new AutoDrive(this);
    WallDistance walls = new WallDistance(hardwareMap);
    boolean blue = isBlue();
    int start = 0;
    float[] pos = null;

    // Before START: choose color, find the robot with the wall sensors
    while (opModeInInit()) {
      if (gamepad1.x) blue = true;
      if (gamepad1.b) blue = false;
      // Which way the robot faces at the start (dpad, as seen from the audience)
      if (gamepad1.dpad_up) heading = 90;
      if (gamepad1.dpad_down) heading = -90;
      if (gamepad1.dpad_right) heading = 0;
      if (gamepad1.dpad_left) heading = 180;

      double front = walls.frontFt();
      double left = walls.leftFt();
      pos = WallPosition.fromWalls(front, left, heading, FLIP_TURNS);

      telemetry.addData("Alliance", (blue ? "BLUE" : "RED") + "   (X = blue, B = red)");
      telemetry.addData("Robot faces", facingText(heading) + "   (dpad to change)");
      telemetry.addData("Front wall", wallText(front, "BACK"));
      telemetry.addData("Left wall", wallText(left, "RIGHT side"));
      if (pos != null) {
        start = nearest(pos);
        telemetry.addData("Robot X / Y ft", "%.2f / %.2f", pos[0], pos[1]);
        telemetry.addData("Route", routeText(start, blue ? BLUE_PARK : RED_PARK));
      } else {
        telemetry.addLine("CAN'T FIND THE ROBOT - it will NOT move.");
        telemetry.addLine("Turn / move the robot until at least one wall shows a distance.");
      }
      telemetry.update();
    }

    // Safety: never drive blind
    if (pos == null) {
      telemetry.addLine("Robot not found by the wall sensors - staying still.");
      telemetry.update();
      return;
    }

    // 1. Drive to the nearest waypoint (skip if already on it)
    if (AutoDrive.distanceFt(pos, CHAIN[start]) > ON_WAYPOINT_FT) {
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

  /** The start direction in words, as seen from the audience. */
  private static String facingText(double heading) {
    if (heading == 90) return "UP - away from audience (row 6)";
    if (heading == 0) return "RIGHT - blue wall (column F)";
    if (heading == 180) return "LEFT - red wall (column A)";
    return "DOWN - toward audience (row 1)";
  }

  /** A wall sensor reading for the Driver Station; no reading = the opposite side touches. */
  private static String wallText(double ft, String oppositeSide) {
    return ft == WallDistance.NO_READING
        ? "none -> assuming the " + oppositeSide + " touches the wall"
        : String.format("%.2f ft", ft);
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
