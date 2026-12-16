/*
 * SUMMARY
 * "Main Controller" TeleOp.
 * Gamepad 1 drives:  left stick = drive / strafe, right stick X = turn.
 *   FIELD-CENTRIC: stick up = robot goes AWAY FROM YOU, whatever way it is turned.
 *     Options / Start = "the robot faces away from me now" (do it if up stops meaning away).
 *     Y / triangle    = field-centric on/off (off = stick up is the robot's own front).
 *   Driving straight: pushing the left stick (almost) straight up drives exactly up, and
 *   when you are not turning the IMU keeps the robot pointing the same way (no circles).
 *     Back / Share    = heading hold on/off (turn it off if the robot ever turns by itself).
 * Gamepad 2:  R2 = spin up + auto-aim at the closest AprilTag; once the flywheel is at speed and
 *                  aimed, the windmill turns until you let go of R2,
 *             R1 = windmill by hand, cross / L1 = intake + servos, triangle = logging on/off.
 * The camera is TagCamera (same setup as Shoot 4). Tags not seen? Run "Tag Tuner".
 */
package org.firstinspires.ftc.teamcode.controller;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.DriveMotors;
import org.firstinspires.ftc.teamcode.shooting.TagCamera;
import org.firstinspires.ftc.teamcode.shooting.aiming.Aiming;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Main Controller")
public class auto extends LinearOpMode {
  // ---- Driving straight (TUNE ON THE ROBOT) ----
  /** Stick values smaller than this count as 0 (old sticks never rest exactly at 0). */
  private static final double STICK_DEADBAND = 0.05;
  /**
   * Left stick pushed mostly up? The small sideways part is ignored, so it drives STRAIGHT.
   * 0.25 = within ~14 degrees of straight up (same for straight sideways). 0 = off.
   */
  private static final double STRAIGHT_SNAP = 0.25;
  /** Hold the heading with the IMU while not turning. Back / Share toggles it in the match. */
  private static final boolean HEADING_HOLD = true;
  /** Turn power per degree off. Robot wobbles left-right? Lower it. Still drifts? Raise it. */
  private static final double HOLD_KP = 0.02;
  private static final double HOLD_MAX = 0.3;
  private static final double HOLD_TOLERANCE_DEG = 1;  // closer than this = leave it alone
  private static final double HOLD_DELAY_MS = 250;     // after a turn, let the robot stop first
  // ----------------------------------------------

  private static final double SERVO_ON = 1.0;
  private static final double SERVO_STOP = 0.5;
  private static final double INTAKE_POWER = 1.0;
  private static final double TRIGGER_THRESHOLD = 0.1;
  private static final double TURN_KP = 1.5;
  private static final double MAX_TURN = 0.6;
  private static final double SPEED_TOLERANCE = 0.1;
  private static final double HEADING_TOLERANCE = Math.toRadians(2);
  private static final double FALLBACK_DISTANCE_FT = 5.0;
  private static final double WINDMILL_STOP = 0.0;
  private static final double WINDMILL_POWER = -1.0;
  /** Tags we may aim at (empty = any tag). The closest one in view is used. */
  private static final int[] HIVE_TAG_IDS = {};
  private static final double TAG_TIMEOUT_MS = 1000; // keep the last distance this long
  private static final double AIM_FRESH_MS = 200;    // only auto-turn on a tag seen this recently

  private DriveMotors drive;
  private DcMotor intake;
  private DcMotorEx shooter;
  private Servo servoLeft, servoRight;
  private CRServo windmill;
  private TagCamera camera;
  private final ElapsedTime holdTimer = new ElapsedTime();
  private boolean hasTarget = false;
  private double tagDistanceFt = 0;
  private double tagErrorRad = 0; // + = target is to the left
  private int tagId = -1;
  private final ElapsedTime tagTimer = new ElapsedTime();
  private double holdHeading = 0;

  private void setServos(double position) {
    servoLeft.setPosition(position);
    servoRight.setPosition(position);
  }

  private void updateTarget() {
    AprilTagDetection d = camera.best(HIVE_TAG_IDS);
    double[] t = TagCamera.target(d);
    if (t != null) {
      tagDistanceFt = t[0];
      tagErrorRad = Math.toRadians(t[1]);
      tagId = d.id;
      tagTimer.reset();
      hasTarget = true;
    } else if (tagTimer.milliseconds() > TAG_TIMEOUT_MS) {
      hasTarget = false;
    }
  }

  private void hiveMoving() {
    telemetry.addData("action", "Movement_To_Hive");
  }

  private static double deadband(double v) {
    return Math.abs(v) < STICK_DEADBAND ? 0 : v;
  }

  @Override
  public void runOpMode() {
    boolean logEnabled = false;
    boolean triangleWasPressed = false;
    boolean feeding = false;
    boolean holdOn = HEADING_HOLD;

    drive = new DriveMotors(hardwareMap); // wheel directions + IMU live in DriveMotors.java
    intake = hardwareMap.get(DcMotor.class, "intake");
    shooter = hardwareMap.get(DcMotorEx.class, "shooter");
    servoLeft = hardwareMap.get(Servo.class, "servoLeft");
    servoRight = hardwareMap.get(Servo.class, "servoRight");
    windmill = hardwareMap.get(CRServo.class, "windmill");

    servoRight.setDirection(Servo.Direction.REVERSE);

    shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    camera = new TagCamera(hardwareMap);

    setServos(SERVO_STOP);
    windmill.setPower(WINDMILL_STOP);
    intake.setPower(0);

    while (opModeInInit()) {
      camera.update(); // sets the short exposure as soon as the camera streams
      telemetry.addData("camera", camera.status());
      telemetry.addData("tags in view", camera.idsInView());
      telemetry.addData("heading deg (turn LEFT by hand = goes UP)", "%.1f", drive.heading());
      telemetry.addLine("Robot must face AWAY from the driver now = 'up' for field-centric");
      telemetry.update();
    }
    holdTimer.reset(); // grab the heading the robot really has at START
    while (opModeIsActive()) {
      camera.update();
      updateTarget();

      boolean shooting = gamepad2.right_trigger > TRIGGER_THRESHOLD;
      boolean aimFresh = hasTarget && tagTimer.milliseconds() < AIM_FRESH_MS;
      double distance = hasTarget ? tagDistanceFt : FALLBACK_DISTANCE_FT;
      double launchSpeed = Aiming.launchSpeed(distance);
      double targetTicks = Aiming.motorTicksPerSecond(launchSpeed);
      double headingError = aimFresh ? tagErrorRad : 0;

      if (shooting) {
        shooter.setVelocity(targetTicks);
      } else {
        shooter.setPower(0);
      }

      boolean speedOk = shooting && targetTicks > 0
          && Math.abs(shooter.getVelocity() - targetTicks) < targetTicks * SPEED_TOLERANCE;
      // Tag seen lately but not this instant -> wait for a fresh look before firing
      boolean headingOk = hasTarget ? aimFresh && Math.abs(headingError) < HEADING_TOLERANCE : true;
      boolean ready = speedOk && headingOk;

      // R2: the windmill starts when ready, then keeps turning until R2 is released (like R1).
      // It does not stop when a shot slows the flywheel for a moment.
      if (!shooting) {
        feeding = false;
      } else if (ready) {
        feeding = true;
      }

      double windmillPower = gamepad2.right_bumper || feeding ? WINDMILL_POWER : WINDMILL_STOP;
      windmill.setPower(windmillPower);
      boolean windmillOn = windmillPower != WINDMILL_STOP;

      if (gamepad2.square) {
        hiveMoving();
      }
      boolean intakeOn = gamepad2.cross || gamepad2.left_bumper;
      intake.setPower(intakeOn ? INTAKE_POWER : 0);
      setServos(intakeOn ? SERVO_ON : SERVO_STOP);

      if (gamepad2.triangle && !triangleWasPressed) {
        logEnabled = !logEnabled;
      }
      triangleWasPressed = gamepad2.triangle;

      // ---- Drive ----
      if (gamepad1.backWasPressed()) holdOn = !holdOn;
      if (gamepad1.yWasPressed()) drive.fieldCentric = !drive.fieldCentric;
      if (gamepad1.startWasPressed()) {
        drive.resetHeading(); // the robot faces away from the driver right now
        holdTimer.reset();    // and hold this new heading, not the old number
      }
      double forward = deadband(-gamepad1.left_stick_y); // stick up = negative y = forward
      double strafe = deadband(gamepad1.left_stick_x);
      double turnStick = deadband(gamepad1.right_stick_x);
      // Mostly up/down -> exactly up/down. Mostly sideways -> exactly sideways.
      if (Math.abs(strafe) < STRAIGHT_SNAP * Math.abs(forward)) strafe = 0;
      if (Math.abs(forward) < STRAIGHT_SNAP * Math.abs(strafe)) forward = 0;

      boolean autoAim = shooting && aimFresh;
      double heading = drive.heading(); // read the IMU once per loop
      double turn = turnStick;
      if (autoAim) {
        turn = -Math.max(-MAX_TURN, Math.min(MAX_TURN, headingError * TURN_KP));
      }
      if (autoAim || turnStick != 0 || !holdOn) {
        holdTimer.reset(); // someone is turning the robot: hold the new heading afterwards
      }
      if (holdTimer.milliseconds() < HOLD_DELAY_MS) {
        holdHeading = heading; // keep the newest heading until the robot has stopped turning
      } else {
        // + error = robot drifted right (clockwise) -> turn left = negative turn
        double error = AutoDrive.angleDiff(holdHeading, heading);
        turn = Math.abs(error) < HOLD_TOLERANCE_DEG ? 0
            : -Math.max(-HOLD_MAX, Math.min(HOLD_MAX, error * HOLD_KP));
      }
      drive.drive(forward, strafe, turn, heading);

      telemetry.addData("field-centric (Y)", drive.fieldCentric ? "ON" : "OFF");
      telemetry.addData("heading hold (Back/Share)", holdOn ? "ON" : "OFF");
      telemetry.addData("heading / holding", "%.1f / %.1f deg", heading, holdHeading);
      telemetry.addData("intake and servos", intakeOn ? "ON" : "OFF");
      telemetry.addData("logging", logEnabled);
      telemetry.addData("shooting (R2)", shooting);
      telemetry.addData("ready", ready);
      telemetry.addData("windmill on", windmillOn);
      telemetry.addData("camera", camera.status());
      telemetry.addData("tags in view", camera.idsInView());
      telemetry.addData("target locked", hasTarget);
      telemetry.addData("tag id", tagId);
      telemetry.addData("Distance ft", distance);
      telemetry.addData("Launch speed ft/s", launchSpeed);
      telemetry.addData("Target ticks/s", targetTicks);
      telemetry.addData("Actual ticks/s", shooter.getVelocity());
      telemetry.addData("Aim error deg (+ = left)", Math.toDegrees(headingError));
      telemetry.update();
    }

    drive.stop();
    camera.close();
  }
}
