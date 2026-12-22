/*
 * SUMMARY
 * "Main Controller" TeleOp: 4-wheel mecanum drive (gamepad 1), intake and shooter (gamepad 2).
 *  - R2 (gamepad 2) shoots: the goBILDA USB camera finds the target tag, Aiming turns its distance
 *    into flywheel speed, and the robot turns toward the tag before feeding.
 *    AIMING: each NEW camera frame gives a target HEADING (the IMU heading when the picture was
 *    taken + the angle to the tag), and the IMU turns the robot to it. The camera is slow and
 *    late, so steering straight from it overshot = the robot spun. The tag seen first stays the
 *    target until R2 is let go.
 *    The flywheel speed comes from Aiming.SHOT_TABLE (speeds that scored in the simulator).
 *    The camera measures from the CAMERA; CAMERA_BEHIND_CENTER_FT turns that into robot center.
 *  - Without a tag it uses FALLBACK_DISTANCE_FT and does not auto-turn.
 *  - Shots too LOW / short? Gamepad 2 D-pad UP = +2% flywheel speed, DOWN = -2% (telemetry
 *    "speed trim"). When it scores, copy that number into SPEED_TRIM so it starts there.
 *    It only fires once the flywheel has been within SPEED_TOLERANCE for STEADY_MS.
 * Drive motor directions come from drive/DriveMotors.java (same as AutoDrive).
 */
package org.firstinspires.ftc.teamcode.controller;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.auto.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.DriveMotors;
import org.firstinspires.ftc.teamcode.shooting.aiming.Aiming;
import org.firstinspires.ftc.teamcode.shooting.aiming.CameraTarget;

@TeleOp(name = "Main Controller")
public class auto extends LinearOpMode {
  private static final double SERVO_ON = 1.0;
  private static final double SERVO_STOP = 0.5;
  private static final double INTAKE_POWER = 1.0;
  private static final double TRIGGER_THRESHOLD = 0.1;
  /** Fire only within this much of the target speed (was 10% = fired while still slow = low). */
  private static final double SPEED_TOLERANCE = 0.03;
  /** ...and only after it has stayed there this long (ms). */
  private static final double STEADY_MS = 150;
  /** Flywheel speed x this. Shots low -> raise. Shots high -> lower. D-pad changes it live. */
  private static final double SPEED_TRIM = 1.0;
  private static final double TRIM_STEP = 0.02;
  // ---- Auto-aim (TUNE ON THE ROBOT) ----
  /** Turn power per degree off the target. Swings past the tag back and forth? Lower it. */
  private static final double AIM_KP = 0.02;
  /** Most turn power auto-aim may use. Too fast = overshoots. */
  private static final double AIM_MAX = 0.4;
  /** Closer than this (degrees) = aimed: OK to fire. Within half of it: stop turning. */
  private static final double AIM_TOLERANCE_DEG = 2;
  /** Same Control Hub mounting as auto/AutoDrive.java. */
  private static final RevHubOrientationOnRobot HUB = new RevHubOrientationOnRobot(
      RevHubOrientationOnRobot.LogoFacingDirection.UP,
      RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
  private static final int HISTORY = 64; // IMU headings kept (~1 s of loops)
  // --------------------------------------
  /**
   * No tag seen = distance unknown: use this one (robot center to opening, ft). 5.75 ft -> ~1020
   * ticks/s, which scores in the simulator from 5.25 to 7 ft. (It was 5.0 = 1110 ticks/s: too fast
   * from 5.5 ft and farther, the ball hit the HIVE.) So without a tag, shoot from 5.25-7 ft.
   */
  private static final double FALLBACK_DISTANCE_FT = 5.75;
  /**
   * Camera-to-tag distance + this = robot center to the HIVE opening. The camera sits 8.5 in from
   * the robot center on the SHOOTING side (robots/meir_shalev.json: Webcam 1 at -8.5 in), and the
   * closest tag is ~3.5 in nearer than the opening center: 12 in total (checked in the sim).
   */
  private static final double CAMERA_BEHIND_CENTER_FT = 1.0;
  private static final double WINDMILL_STOP = 0.0;
  private static final double WINDMILL_POWER = -1.0;
  private static final double WINDMILL_PUSH_MS = 400;
  private static final double WINDMILL_RETURN_MS = 400;

  private DcMotor frontLeft, frontRight, backLeft, backRight;
  private DcMotor intake;
  private DcMotorEx shooter;
  private Servo servoLeft, servoRight;
  private CRServo windmill;
  private final ElapsedTime feedTimer = new ElapsedTime();
  private final ElapsedTime steadyTimer = new ElapsedTime();
  private CameraTarget camera; // goBILDA USB camera: shooting target tag
  private IMU imu;
  private double aimHeading = 0; // IMU heading (deg) that points at the tag
  // Recent IMU headings + when they were read: where the robot pointed when a frame was taken
  private final double[] histHeading = new double[HISTORY];
  private final long[] histNanos = new long[HISTORY];
  private int histNext = 0, histCount = 0;
  private double lastBackLeft = 0;
  private double lastBackRight = 0;

  private void drive(double forward, double strafe, double turn) {
    double fl = forward + strafe + turn;
    double fr = forward - strafe - turn;
    double bl = forward - strafe + turn;
    double br = forward + strafe - turn;

    double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
        Math.max(Math.abs(bl), Math.abs(br)));
    if (max > 1.0) {
      fl /= max;
      fr /= max;
      bl /= max;
      br /= max;
    }

    frontLeft.setPower(fl);
    frontRight.setPower(fr);
    backLeft.setPower(bl);
    backRight.setPower(br);
    lastBackLeft = bl;
    lastBackRight = br;
  }

  private void rememberHeading(double heading) {
    histHeading[histNext] = heading;
    histNanos[histNext] = System.nanoTime();
    histNext = (histNext + 1) % HISTORY;
    histCount = Math.min(histCount + 1, HISTORY);
  }

  /** The IMU heading at that time (System.nanoTime), or `now` if nothing is remembered. */
  private double headingAt(long nanos, double now) {
    double best = now;
    long bestGap = Long.MAX_VALUE;
    for (int i = 0; i < histCount; i++) {
      long gap = Math.abs(histNanos[i] - nanos);
      if (gap < bestGap) {
        bestGap = gap;
        best = histHeading[i];
      }
    }
    return best;
  }

  private void setServos(double position) {
    servoLeft.setPosition(position);
    servoRight.setPosition(position);
  }

  private void hiveMoving() {
    telemetry.addData("action", "Movement_To_Hive");
  }

  @Override
  public void runOpMode() {
    boolean logEnabled = false;
    boolean triangleWasPressed = false;
    boolean feeding = false;
    boolean fedThisHold = false;
    double speedTrim = SPEED_TRIM;

    frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
    frontRight = hardwareMap.get(DcMotor.class, "frontRight");
    backLeft = hardwareMap.get(DcMotor.class, "backLeft");
    backRight = hardwareMap.get(DcMotor.class, "backRight");
    intake = hardwareMap.get(DcMotor.class, "intake");
    shooter = hardwareMap.get(DcMotorEx.class, "shooter");
    servoLeft = hardwareMap.get(Servo.class, "servoLeft");
    servoRight = hardwareMap.get(Servo.class, "servoRight");
    windmill = hardwareMap.get(CRServo.class, "windmill");

    // Left side forward, right side reversed.
    // Keep the same as auto/AutoDrive.java and debug/MotorTest.java (check with "Motor Test").
    // Wheel directions come from DriveMotors, the same as AutoDrive (check with "Wheel Test")
    frontLeft.setDirection(DriveMotors.FRONT_LEFT);
    frontRight.setDirection(DriveMotors.FRONT_RIGHT);
    backLeft.setDirection(DriveMotors.BACK_LEFT);
    backRight.setDirection(DriveMotors.BACK_RIGHT);
    servoRight.setDirection(Servo.Direction.REVERSE);

    shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    // The camera is a goBILDA USB camera (config name "Webcam 1")
    camera = new CameraTarget(hardwareMap);
    imu = hardwareMap.get(IMU.class, "imu");
    imu.initialize(new IMU.Parameters(HUB));
    imu.resetYaw();

    setServos(SERVO_STOP);
    windmill.setPower(WINDMILL_STOP);
    intake.setPower(0);

    waitForStart();
    while (opModeIsActive()) {
      double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES); // + = left
      rememberHeading(heading);
      boolean shooting = gamepad2.right_trigger > TRIGGER_THRESHOLD;
      camera.update();
      boolean hasTarget = camera.hasTarget();
      if (camera.newSighting()) {
        aimHeading = headingAt(camera.frameNanos(), heading) + Math.toDegrees(camera.bearingRad());
        if (shooting) camera.lock(camera.tagId()); // stay on this tag while R2 is held
      }
      if (!shooting) camera.lock(-1);

      // robot center to the opening, ft (what SHOT_TABLE is measured in)
      double distance = hasTarget ? camera.distanceFt() + CAMERA_BEHIND_CENTER_FT
          : FALLBACK_DISTANCE_FT;
      if (gamepad2.dpadUpWasPressed()) speedTrim += TRIM_STEP;
      if (gamepad2.dpadDownWasPressed()) speedTrim = Math.max(0.5, speedTrim - TRIM_STEP);
      double targetTicks = Aiming.ticksForDistance(distance) * speedTrim;
      double launchSpeed = Aiming.launchSpeedFromTicks(targetTicks);
      // + = tag is left of where the robot points NOW (from the IMU: no camera delay)
      double aimError = hasTarget ? AutoDrive.angleDiff(aimHeading, heading) : 0;

      if (shooting) {
        shooter.setVelocity(targetTicks);
      } else {
        shooter.setPower(0);
      }

      boolean inTolerance = shooting && targetTicks > 0
          && Math.abs(shooter.getVelocity() - targetTicks) < targetTicks * SPEED_TOLERANCE;
      if (!inTolerance) steadyTimer.reset();
      boolean speedOk = inTolerance && steadyTimer.milliseconds() >= STEADY_MS;
      boolean headingOk = Math.abs(aimError) < AIM_TOLERANCE_DEG;
      // Closer than MIN_DISTANCE_FT no speed scores (the ball hits the HIVE): don't auto-fire.
      // R1 still feeds by hand.
      boolean farEnough = !hasTarget || distance >= Aiming.MIN_DISTANCE_FT;
      boolean ready = speedOk && headingOk && farEnough;

      if (!shooting) {
        feeding = false;
        fedThisHold = false;
      } else if (ready && !fedThisHold && !feeding) {
        feeding = true;
        feedTimer.reset();
      }

      double windmillPower = WINDMILL_STOP;
      if (gamepad2.right_bumper) {
        windmillPower = WINDMILL_POWER;
      } else if (feeding) {
        double elapsed = feedTimer.milliseconds();
        if (elapsed < WINDMILL_PUSH_MS) {
          windmillPower = WINDMILL_POWER;
        } else if (elapsed < WINDMILL_PUSH_MS + WINDMILL_RETURN_MS) {
          windmillPower = WINDMILL_STOP;
        } else {
          feeding = false;
          fedThisHold = true;
        }
      }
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

      double forward = -gamepad1.left_stick_y;
      double strafe = gamepad1.left_stick_x;
      double turn = gamepad1.right_stick_x;
      if (shooting && hasTarget) {
        // + error = tag to the left -> turn left = negative turn (turn + = clockwise)
        turn = Math.abs(aimError) < AIM_TOLERANCE_DEG / 2 ? 0
            : -Math.max(-AIM_MAX, Math.min(AIM_MAX, aimError * AIM_KP));
      }
      drive(forward, strafe, turn);

      telemetry.addData("intake and servos", intakeOn ? "ON" : "OFF");
      telemetry.addData("logging", logEnabled);
      telemetry.addData("back left power", lastBackLeft);
      telemetry.addData("back right power", lastBackRight);
      telemetry.addData("shooting (R2)", shooting);
      telemetry.addData("ready", ready);
      telemetry.addData("windmill on", windmillOn);
      telemetry.addData("camera", camera.isConnected() ? "connected" : "NOT FOUND (config name: Webcam 1)");
      telemetry.addData("camera size", camera.sizeText());
      telemetry.addData("tags in view", camera.visibleIds());
      telemetry.addData("target locked", hasTarget);
      telemetry.addData("tag id", camera.tagId());
      telemetry.addData("Distance ft (robot center)", "%.2f %s", distance,
          hasTarget ? "(camera)" : "(NO TAG: guessed, stand 5.25-7 ft away)");
      if (hasTarget && distance < Aiming.MIN_DISTANCE_FT) {
        telemetry.addLine("TOO CLOSE (won't fire): back up to " + Aiming.MIN_DISTANCE_FT + "+ ft");
      }
      telemetry.addData("Launch speed ft/s", launchSpeed);
      telemetry.addData("speed trim (D-pad up/down)", "%.2f", speedTrim);
      telemetry.addData("Target ticks/s", targetTicks);
      telemetry.addData("Actual ticks/s", shooter.getVelocity());
      telemetry.addData("heading deg (+ = left)", heading);
      telemetry.addData("Aim error deg (+ = left)", aimError);
      telemetry.update();
    }

    camera.stop();
  }
}