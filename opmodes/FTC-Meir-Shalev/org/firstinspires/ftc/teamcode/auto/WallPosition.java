/*
 * SUMMARY
 * Turns the two wall distances (sensors/WallDistance) into the robot's X / Y on the grid.
 *  - X = feet from the "a" wall, Y = feet from the "1" wall (same as ArenaGrid points)
 *  - Needs the direction the robot faces (grid degrees: 0 = toward g, 90 = toward 7,
 *    180 = toward a, -90 = toward 1). The robot must be square to the walls.
 *  - Rule G304: the robot starts TOUCHING a wall. So a sensor with no reading (wall farther
 *    than 2 m) means the OPPOSITE side touches a wall: front empty = back touches,
 *    left empty = right side touches. Returns null only if BOTH sensors have no reading.
 * Before competition: measure FRONT_OFFSET_FT and LEFT_OFFSET_FT.
 */
package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.arina.ArenaGrid;
import org.firstinspires.ftc.teamcode.sensors.WallDistance;

public class WallPosition {
  // ---- MEASURE ON THE ROBOT ----
  /** Feet from the robot center to the front sensor face. */
  private static final double FRONT_OFFSET_FT = 8.9 / 12.0; // from the simulator robot file
  /** Feet from the robot center to the left sensor face. */
  private static final double LEFT_OFFSET_FT = 8.9 / 12.0;  // from the simulator robot file
  /** Feet from the robot center to its back / right side (half the robot: 17.8 in / 2). */
  private static final double HALF_LENGTH_FT = 8.9 / 12.0;
  private static final double HALF_WIDTH_FT = 8.9 / 12.0;
  // ------------------------------

  /**
   * Robot center {x, y} in feet, or null if BOTH sensors have no reading.
   * flip = the same FLIP_TURNS used for driving (grid is mirrored, so "left" is the other way).
   */
  public static float[] fromWalls(double frontFt, double leftFt, double headingDeg, boolean flip) {
    boolean noFront = frontFt == WallDistance.NO_READING;
    boolean noLeft = leftFt == WallDistance.NO_READING;
    if (noFront && noLeft) {
      return null; // nothing measured: don't guess
    }
    double leftDir = headingDeg + (flip ? -90 : 90);
    float[] pos = {Float.NaN, Float.NaN};
    if (noFront) apply(pos, headingDeg + 180, HALF_LENGTH_FT);  // back touches the wall
    else apply(pos, headingDeg, frontFt + FRONT_OFFSET_FT);
    if (noLeft) apply(pos, leftDir + 180, HALF_WIDTH_FT);       // right side touches the wall
    else apply(pos, leftDir, leftFt + LEFT_OFFSET_FT);
    return pos;
  }

  /** One sensor looking in direction dirDeg sees a wall distFt away: fill in that coordinate. */
  private static void apply(float[] pos, double dirDeg, double distFt) {
    int dir = (int) Math.round(((dirDeg % 360) + 360) % 360 / 90) % 4;
    switch (dir) {
      case 0: pos[0] = (float) (ArenaGrid.FIELD_FT - distFt); break; // looking at the g wall
      case 1: pos[1] = (float) (ArenaGrid.FIELD_FT - distFt); break; // looking at the 7 wall
      case 2: pos[0] = (float) distFt; break;                         // looking at the a wall
      default: pos[1] = (float) distFt; break;                        // looking at the 1 wall
    }
  }
}
