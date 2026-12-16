/*
 * SUMMARY
 * Autonomous "Shoot 4": starts in the alliance's BACK-LEFT CORNER holding 4 balls, shoots them
 * at a hive tag of ITS OWN COLOUR, then parks in the alliance's park tile.
 * Nothing is timed or guessed: position = wall sensors + encoders + IMU, aiming = the camera.
 *  0. INIT (gamepad 1: X = blue, B = red). Put the robot in the corner, square to the walls,
 *     FRONT toward the wall (blue: the "1" wall, red: the "7" wall). The wall sensors give its
 *     X / Y; with no reading it assumes the middle of the corner tile.
 *  1. Slides out of the corner (back + sideways, no turning: it can't turn against the walls)
 *     until it is 2 ft from both walls, then measures X / Y again with the wall sensors.
 *  2. Searches for a tag of its own colour ONLY (red robot = red tags, blue robot = blue tags):
 *     faces where its hive should be, sweeps a few angles, drives a step closer if not seen.
 *  3. Aims (average frames -> IMU turn -> check again, until < 1 degree), drives straight at
 *     the tag until it is SHOOT_DISTANCE_FT away, aims again.
 *  4. For each of the 4 balls: waits for a steady flywheel speed, then turns the windmill
 *     Shooter.FEED_DEG degrees (520), which pushes the ball into the flywheel.
 *  5. Parks: drives to the alliance waypoint (around the hives if they are in the way), squares
 *     up, measures X / Y with the wall sensors and slides into the middle of the park tile.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.arina.ArenaGrid;
import org.firstinspires.ftc.teamcode.sensors.WallDistance;
import org.firstinspires.ftc.teamcode.shooting.Shooter;

@Autonomous(name = "Shoot 4")
public class ShootAuto extends LinearOpMode {
  // ---- TUNE ON THE ROBOT ----
  // 2 hives x 2 sides x 4 tags = 8 tags per hive (16 total). List each hive's blue tags and red
  // tags (both sides together, any amount). -1 = empty slot.
  private static final int[] BLUE_HIVE_BLUE_TAGS = {42, 43, 44, 45}, BLUE_HIVE_RED_TAGS = {38, 39, 40, 41};
  private static final int[] RED_HIVE_BLUE_TAGS = {30, 31, 32, 33}, RED_HIVE_RED_TAGS = {34, 35, 36, 37};
  /** The robot only looks at tags of its own alliance colour (on either hive, closest one wins). */
  private static final int[] BLUE_TAGS = join(BLUE_HIVE_BLUE_TAGS, RED_HIVE_BLUE_TAGS);
  private static final int[] RED_TAGS = join(RED_HIVE_RED_TAGS, BLUE_HIVE_RED_TAGS);
  /** Where each hive is on the grid (feet, like ArenaGrid points). Rough is fine. */
  // From ArenaGrid: red hive = tiles {2,2}+{2,3} (lines c..d, 3..5), blue = tiles {3,2}+{3,3}
  // (lines d..e, 3..5). These are the centers, in feet from the "a" wall / "1" wall.
  private static final float[] BLUE_HIVE = {7, 6}, RED_HIVE = {5, 6};
  /**
   * Start = the back-left corner as the drivers see it: blue = corner g1, red = corner a7.
   * The point is only used when the wall sensors have no reading (middle of the corner tile).
   * Heading = where the FRONT points (grid degrees: 0 = g, 90 = 7, 180 = a, -90 = 1). The front
   * and left sensors must look at the two corner walls.
   */
  private static final float[] BLUE_START = {11, 1}, RED_START = {1, 11};
  private static final double BLUE_START_HEADING = -90, RED_START_HEADING = 90;
  /** Park = the middle of the alliance's park tile. */
  private static final float[] BLUE_PARK_SPOT = ArenaGrid.tileCenter(ArenaGrid.BluePark);
  private static final float[] RED_PARK_SPOT = ArenaGrid.tileCenter(ArenaGrid.RedPark);
  private static final double SHOOT_DISTANCE_FT = 4;   // always shoot from here = same shot every time
  private static final int BALLS = 4;
  private static final double[] SWEEP_DEG = {0, -25, 25, -50, 50}; // angles tried around the hive direction
  private static final double SEARCH_STEP_FT = 1.5;    // drive this much closer if the tag is not seen
  private static final double SEARCH_TIMEOUT_S = 12;
  /** Half the robot, corner to corner, + a little: room it needs to turn or pass something. */
  private static final double ROBOT_RADIUS_FT = 1.0;
  // ---------------------------
  private static final double TURN_ROOM_FT = 2;         // this far from the walls before turning
  private static final double WALL_MARGIN_FT = 1.25;    // never drive the middle closer to a wall
  private static final double WALL_FIX_MAX_FT = 2;      // wall reading farther off than this = not a wall
  private static final double PARK_TOLERANCE_FT = 0.2;
  private static final double MIN_MOVE_FT = 0.1;
  private static final double AIM_TOLERANCE_DEG = 1;
  private static final int AIM_TRIES = 4;
  private static final int LOOK_FRAMES = 10;            // frames averaged for every aim
  private static final long SETTLE_MS = 200;            // let the robot stop shaking before looking
  private static final double SPEED_TIMEOUT_MS = 2500;
  private static final double STOP_SHOOTING_S = 22;     // no new ball after this (one takes ~3 s), then park

  private AutoDrive drive;
  private Shooter shooter;
  private WallDistance walls;
  private final ElapsedTime clock = new ElapsedTime();
  private float[] pos;         // robot X / Y in feet, kept up to date while driving
  private double startHeading; // grid direction the robot faces at the start (square to the walls)
  private double imuStart;     // IMU yaw when the match started

  @Override
  public void runOpMode() {
    drive = new AutoDrive(this);
    shooter = new Shooter(this);
    walls = new WallDistance(hardwareMap);
    boolean blue = true;

    while (opModeInInit()) {
      if (gamepad1.x) blue = true;
      if (gamepad1.b) blue = false;
      shooter.tagIds = blue ? BLUE_TAGS : RED_TAGS;
      startHeading = blue ? BLUE_START_HEADING : RED_START_HEADING;
      pos = WallPosition.fromWalls(walls.frontFt(), walls.leftFt(), startHeading, parking.FLIP_TURNS);
      boolean fromWalls = pos != null;
      if (!fromWalls) pos = (blue ? BLUE_START : RED_START).clone();
      double[] t = shooter.look(3);
      telemetry.addData("Alliance", blue ? "BLUE (only blue tags)" : "RED (only red tags)");
      telemetry.addData("Camera", shooter.cameraStatus());
      telemetry.addData("Tag ids in view", shooter.idsInView());
      telemetry.addData("Robot X / Y ft", String.format("%.2f / %.2f (%s)", pos[0], pos[1],
          fromWalls ? "wall sensors" : "no wall reading - assuming the corner"));
      telemetry.addData("My tag", t == null ? "not seen (normal in the corner)"
          : String.format("%.2f ft, error %.1f deg (+ = left)", t[0], t[1]));
      telemetry.addLine("X = blue, B = red. Front toward the " + (blue ? "\"1\"" : "\"7\"") + " wall");
      telemetry.update();
    }
    if (!opModeIsActive()) { // stopped before START
      shooter.close();
      return;
    }
    clock.reset();
    imuStart = drive.heading();

    // 1. Out of the corner, then find out where we really are
    say("Leaving the corner");
    slide(awayFromWalls(pos));
    squareUpAndFix();

    // 2. Find one of OUR tags, aim
    double[] t = search(blue ? BLUE_HIVE : RED_HIVE);

    // 3. Drive to the shooting distance (flywheel already speeding up), aim again
    if (t != null) {
      shooter.spinUp(SHOOT_DISTANCE_FT);
      double ft = insideField(t[0] - SHOOT_DISTANCE_FT);
      say(String.format("Driving %.2f ft to the shooting spot", ft));
      forward(ft);
      t = aim();
    }

    // 4. Shoot: steady speed -> windmill turns Shooter.FEED_DEG = one ball goes out
    if (t != null) {
      shooter.spinUp(t[0]);
      for (int ball = 1; ball <= BALLS && opModeIsActive() && clock.seconds() < STOP_SHOOTING_S; ball++) {
        double[] check = shooter.look(5); // the robot can get nudged by a shot
        if (check != null && Math.abs(check[1]) > AIM_TOLERANCE_DEG) aim();
        say(String.format("Ball %d of %d: speed %.0f / %.0f", ball, BALLS, shooter.velocity(), shooter.target()));
        shooter.waitAtSpeed(SPEED_TIMEOUT_MS);
        shooter.feed(Shooter.FEED_DEG);
      }
    }
    shooter.stop();

    // 5. Park
    park(blue);
    shooter.close();
  }

  /**
   * Face where the hive should be and sweep a few angles around it. Not seen? Drive a step
   * closer and sweep again. Returns the aimed {ft, deg}, or null if our tag was never seen.
   */
  private double[] search(float[] hive) {
    while (opModeIsActive() && clock.seconds() < SEARCH_TIMEOUT_S) {
      double toHive = bearingTo(hive);
      for (double offset : SWEEP_DEG) {
        say(String.format("Searching at (%.1f, %.1f), angle %+.0f", pos[0], pos[1], offset));
        face(toHive + offset);
        sleep(SETTLE_MS);
        if (shooter.look(3) != null) return aim();
        if (clock.seconds() >= SEARCH_TIMEOUT_S) return null;
      }
      if (AutoDrive.distanceFt(pos, hive) < SHOOT_DISTANCE_FT + SEARCH_STEP_FT) return null; // too close
      face(toHive);
      forward(SEARCH_STEP_FT);
    }
    return null;
  }

  /** Look, turn by the error with the IMU, repeat until on target. Returns the last {ft, deg}. */
  private double[] aim() {
    for (int i = 0; i < AIM_TRIES && opModeIsActive(); i++) {
      double[] t = shooter.look(LOOK_FRAMES);
      if (t == null || Math.abs(t[1]) < AIM_TOLERANCE_DEG) return t;
      say(String.format("Aiming: %.2f ft, error %.1f deg", t[0], t[1]));
      drive.turnDegrees(t[1]); // camera error is physical left/right, no grid flip
      sleep(SETTLE_MS);
    }
    return shooter.look(LOOK_FRAMES);
  }

  /**
   * To the alliance's waypoint (F2 blue, B6 red; around the hives on the safe chain if they
   * are in the way), square up, fix X / Y with the wall sensors, then slide into the park tile
   * without turning (the tile is right beside the wall).
   */
  private void park(boolean blue) {
    float[] spot = blue ? BLUE_PARK_SPOT : RED_PARK_SPOT;
    int end = blue ? parking.BLUE_PARK : parking.RED_PARK;
    say("Parking");
    if (!clear(parking.CHAIN[end])) {
      int i = nearestClearWaypoint();
      goTo(parking.CHAIN[i]);
      for (int step = end > i ? 1 : -1; i != end && opModeIsActive(); i += step) {
        goTo(parking.CHAIN[i + step]);
      }
    } else {
      goTo(parking.CHAIN[end]);
    }
    squareUpAndFix();
    slide(spot);
    // Strafing slips: look at the walls once more and close the last few inches
    if (squareUpAndFix() && AutoDrive.distanceFt(pos, spot) > PARK_TOLERANCE_FT) slide(spot);
    say(String.format("Parked at (%.1f, %.1f)", pos[0], pos[1]));
  }

  // ---- Position tracking (grid degrees: 0 = toward g, 90 = toward 7) ----

  private double gridHeading() {
    double turned = AutoDrive.angleDiff(drive.heading(), imuStart);
    return startHeading + (parking.FLIP_TURNS ? -turned : turned);
  }

  private void face(double gridDeg) {
    double turn = AutoDrive.angleDiff(gridDeg, gridHeading());
    if (Math.abs(turn) > 1) drive.turnDegrees(parking.FLIP_TURNS ? -turn : turn);
  }

  /** Drive straight and update X / Y. */
  private void forward(double ft) {
    if (Math.abs(ft) < MIN_MOVE_FT) return;
    double h = Math.toRadians(gridHeading());
    drive.driveFeet(ft);
    pos = new float[] {(float) (pos[0] + ft * Math.cos(h)), (float) (pos[1] + ft * Math.sin(h))};
  }

  /** Turn toward p, then drive straight to it. */
  private void goTo(float[] p) {
    double d = AutoDrive.distanceFt(pos, p);
    if (d < 0.25) return;
    face(bearingTo(p));
    forward(d);
  }

  /** Move to p WITHOUT turning: the straight part by driving, the sideways part by strafing. */
  private void slide(float[] p) {
    double h = Math.toRadians(gridHeading());
    double r = h + Math.toRadians(parking.FLIP_TURNS ? 90 : -90); // the robot's right side
    double dx = p[0] - pos[0], dy = p[1] - pos[1];
    double ahead = dx * Math.cos(h) + dy * Math.sin(h);
    double right = dx * Math.cos(r) + dy * Math.sin(r);
    if (Math.abs(ahead) > MIN_MOVE_FT) drive.driveFeet(ahead);
    if (Math.abs(right) > MIN_MOVE_FT) drive.strafeFeet(right);
    pos = p.clone();
  }

  /**
   * Face the start direction again (square to the walls, sensors looking at them) and take
   * X / Y from the wall sensors. Returns false (and keeps the encoder position) if a sensor has
   * no reading, or sees something far from where the robot should be (another robot, a ball).
   */
  private boolean squareUpAndFix() {
    face(startHeading);
    sleep(SETTLE_MS);
    float[] seen = WallPosition.fromWalls(walls.frontFt(), walls.leftFt(), startHeading, parking.FLIP_TURNS);
    if (seen == null || AutoDrive.distanceFt(pos, seen) > WALL_FIX_MAX_FT) return false;
    pos = seen;
    return true;
  }

  /** The closest point to p that is TURN_ROOM_FT away from every wall. */
  private static float[] awayFromWalls(float[] p) {
    float lo = (float) TURN_ROOM_FT, hi = (float) (ArenaGrid.FIELD_FT - TURN_ROOM_FT);
    return new float[] {Math.max(lo, Math.min(hi, p[0])), Math.max(lo, Math.min(hi, p[1]))};
  }

  /** Shorten a straight drive so the robot's middle stays WALL_MARGIN_FT away from every wall. */
  private double insideField(double ft) {
    double h = Math.toRadians(gridHeading());
    double lo = WALL_MARGIN_FT, hi = ArenaGrid.FIELD_FT - WALL_MARGIN_FT;
    while (Math.abs(ft) > MIN_MOVE_FT) {
      double x = pos[0] + ft * Math.cos(h), y = pos[1] + ft * Math.sin(h);
      if (x >= lo && x <= hi && y >= lo && y <= hi) return ft;
      ft *= 0.9;
    }
    return 0;
  }

  /** Can the robot drive straight from where it is to p without touching the hives? */
  private boolean clear(float[] p) {
    return ArenaGrid.clearOfHives(pos, p, ROBOT_RADIUS_FT);
  }

  /** The closest safe-chain waypoint we can drive straight to (the closest one if none is clear). */
  private int nearestClearWaypoint() {
    int best = -1, nearest = 0;
    for (int i = 0; i < parking.CHAIN.length; i++) {
      double d = AutoDrive.distanceFt(pos, parking.CHAIN[i]);
      if (d < AutoDrive.distanceFt(pos, parking.CHAIN[nearest])) nearest = i;
      if (clear(parking.CHAIN[i]) && (best < 0 || d < AutoDrive.distanceFt(pos, parking.CHAIN[best]))) best = i;
    }
    return best >= 0 ? best : nearest;
  }

  private double bearingTo(float[] p) {
    return Math.toDegrees(Math.atan2(p[1] - pos[1], p[0] - pos[0]));
  }

  private static int[] join(int[] a, int[] b) {
    int[] all = new int[a.length + b.length];
    System.arraycopy(a, 0, all, 0, a.length);
    System.arraycopy(b, 0, all, a.length, b.length);
    return all;
  }

  private void say(String s) {
    telemetry.addData("Step", s);
    telemetry.update();
  }
}
