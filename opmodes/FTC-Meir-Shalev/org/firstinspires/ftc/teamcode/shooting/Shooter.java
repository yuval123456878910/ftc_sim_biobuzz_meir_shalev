/*
 * SUMMARY
 * Everything for accurate shooting, in one place (camera + flywheel + windmill feeder).
 *  - look(frames):    averages several AprilTag frames -> {distanceFt, errorDeg} measured from the
 *                     SHOOTER to the hive OPENING, null if no tag. The camera, its offsets and the
 *                     distance math live in TagCamera. errorDeg + = target is to the LEFT.
 *  - spinUp(ft):      flywheel speed for that distance (Aiming physics x SPEED_TRIM)
 *  - waitAtSpeed(ms): waits until the speed has been steady for STEADY_MS
 *  - feed(degrees):   windmill turns that many degrees = pushes one ball into the flywheel
 * Before competition: measure TagCamera's offsets, then tune SPEED_TRIM on the field and
 * measure WINDMILL_DEG_PER_S with the "Windmill Test" op mode.
 */
package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.shooting.aiming.Aiming;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class Shooter {
  // ---- MEASURE / TUNE ON THE ROBOT ----
  /** Shots short -> raise 2-3%. Shots long -> lower. */
  public static double SPEED_TRIM = 1.0;
  /** How far the windmill turns to push ONE ball into the flywheel, degrees. */
  public static double FEED_DEG = 520;
  /**
   * How fast the windmill turns at full power, degrees per second. The windmill is a
   * continuous servo with no encoder, so "turn 520 degrees" = run it for 520 / this seconds.
   * Measure it with "Windmill Test": B spins 5 seconds, count the turns, turns x 72 = this.
   * 225 = estimate from the robot: 0.4 s at full power turned it about 90 degrees.
   */
  public static double WINDMILL_DEG_PER_S = 225;
  /** Pause after every feed, so the ball is gone before the next one moves. */
  public static double RETURN_MS = 400;
  // -------------------------------------
  private static final double SPEED_TOLERANCE = 0.02; // 2% of target
  private static final double STEADY_MS = 250;        // must stay in tolerance this long
  private static final double LOOK_TIMEOUT_MS = 1000;
  private static final double WINDMILL_POWER = -1.0;
  private static final double INTAKE_POWER = 1.0, SERVO_ON = 1.0, SERVO_STOP = 0.5;

  /** Only use these tag ids. -1 entries are ignored; no real id at all = any tag. */
  public int[] tagIds = {};
  private double targetTicks = 0;

  private final LinearOpMode op;
  private final DcMotorEx shooter;
  private final DcMotor intake;
  private final Servo servoLeft, servoRight;
  private final CRServo windmill;
  private final TagCamera camera;
  private final ElapsedTime steady = new ElapsedTime();

  public Shooter(LinearOpMode op) {
    this.op = op;
    shooter = op.hardwareMap.get(DcMotorEx.class, "shooter");
    intake = op.hardwareMap.get(DcMotor.class, "intake");
    servoLeft = op.hardwareMap.get(Servo.class, "servoLeft");
    servoRight = op.hardwareMap.get(Servo.class, "servoRight");
    windmill = op.hardwareMap.get(CRServo.class, "windmill");
    servoRight.setDirection(Servo.Direction.REVERSE);
    shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    camera = new TagCamera(op.hardwareMap);
    stop();
  }

  /** Average of up to `frames` new camera frames: {distanceFt, errorDeg}, or null if no tag. */
  public double[] look(int frames) {
    camera.update();
    if (!camera.streaming()) return null; // no camera, or it is still starting
    double distance = 0, error = 0;
    int n = 0, lockedId = -1; // average ONE tag only: each tag sits in a different spot
    ElapsedTime timer = new ElapsedTime();
    while ((op.opModeInInit() || op.opModeIsActive())
        && n < frames && timer.milliseconds() < LOOK_TIMEOUT_MS) {
      camera.update();
      List<AprilTagDetection> fresh = camera.fresh(); // null = no new frame yet
      if (fresh == null) { op.sleep(5); continue; }
      AprilTagDetection d = TagCamera.closest(fresh, lockedId >= 0 ? new int[] {lockedId} : tagIds);
      if (d == null) continue;
      lockedId = d.id;
      double[] t = TagCamera.target(d);
      distance += t[0];
      error += t[1];
      n++;
    }
    return n == 0 ? null : new double[] {distance / n, error / n};
  }

  public void spinUp(double distanceFt) {
    targetTicks = Aiming.motorTicksPerSecond(Aiming.launchSpeed(distanceFt)) * SPEED_TRIM;
    shooter.setVelocity(targetTicks);
  }

  /** True once the flywheel has been within 2% of the target for STEADY_MS. */
  public boolean atSpeed() {
    boolean ok = targetTicks > 0
        && Math.abs(shooter.getVelocity() - targetTicks) < targetTicks * SPEED_TOLERANCE;
    if (!ok) steady.reset();
    return ok && steady.milliseconds() >= STEADY_MS;
  }

  public boolean waitAtSpeed(double timeoutMs) {
    ElapsedTime timer = new ElapsedTime();
    steady.reset();
    while (op.opModeIsActive() && !atSpeed() && timer.milliseconds() < timeoutMs) op.idle();
    return atSpeed();
  }

  /**
   * Turn the windmill by this many degrees: pushes one ball into the flywheel. The intake runs
   * too, so the next ball moves up. Timed with WINDMILL_DEG_PER_S (the servo has no encoder).
   */
  public void feed(double degrees) {
    setFeed(true);
    op.sleep(Math.round(degrees / WINDMILL_DEG_PER_S * 1000));
    setFeed(false);
    op.sleep((long) RETURN_MS);
  }

  /** Camera frames per second (should be 15+ for good detection). */
  public double fps() { return camera.fps(); }

  /** Ids of every tag in the last frame, even unwanted ones, for telemetry. */
  public String idsInView() { return camera.idsInView(); }

  /** Camera state, size and fps, or why there is no camera. */
  public String cameraStatus() { return camera.status(); }

  public double velocity() { return shooter.getVelocity(); }
  public double target() { return targetTicks; }

  public void stop() {
    targetTicks = 0;
    shooter.setPower(0);
    setFeed(false);
  }

  public void close() {
    stop();
    camera.close();
  }

  private void setFeed(boolean on) {
    windmill.setPower(on ? WINDMILL_POWER : 0);
    intake.setPower(on ? INTAKE_POWER : 0);
    servoLeft.setPosition(on ? SERVO_ON : SERVO_STOP);
    servoRight.setPosition(on ? SERVO_ON : SERVO_STOP);
  }
}
