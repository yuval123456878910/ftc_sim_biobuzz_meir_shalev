/*
 * SUMMARY
 * "Main Controller" TeleOp: 4-wheel mecanum drive (gamepad 1), intake and shooter (gamepad 2).
 *  - R2 (gamepad 2) shoots: the Limelight 3A finds the target tag, Aiming turns its distance
 *    into flywheel speed, and the robot turns toward the tag before feeding.
 *  - Without a tag it uses FALLBACK_DISTANCE_FT and does not auto-turn.
 * Drive motor directions must match auto/AutoDrive.java (check with debug "Motor Test").
 */
package org.firstinspires.ftc.teamcode.controller;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.shooting.aiming.Aiming;
import org.firstinspires.ftc.teamcode.shooting.aiming.LimelightTarget;

@TeleOp(name = "Main Controller")
public class auto extends LinearOpMode {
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
  private static final double WINDMILL_PUSH_MS = 400;
  private static final double WINDMILL_RETURN_MS = 400;

  private DcMotor frontLeft, frontRight, backLeft, backRight;
  private DcMotor intake;
  private DcMotorEx shooter;
  private Servo servoLeft, servoRight;
  private CRServo windmill;
  private final ElapsedTime feedTimer = new ElapsedTime();
  private LimelightTarget camera; // Limelight 3A: shooting target tag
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
    frontLeft.setDirection(DcMotor.Direction.FORWARD);
    backLeft.setDirection(DcMotor.Direction.FORWARD);
    frontRight.setDirection(DcMotor.Direction.REVERSE);
    backRight.setDirection(DcMotor.Direction.REVERSE);
    servoRight.setDirection(Servo.Direction.REVERSE);

    shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    // The camera is a Limelight 3A (not a USB webcam)
    camera = new LimelightTarget(hardwareMap);

    setServos(SERVO_STOP);
    windmill.setPower(WINDMILL_STOP);
    intake.setPower(0);

    waitForStart();
    while (opModeIsActive()) {
      camera.update();
      boolean hasTarget = camera.hasTarget();

      boolean shooting = gamepad2.right_trigger > TRIGGER_THRESHOLD;
      double distance = hasTarget ? camera.distanceFt() : FALLBACK_DISTANCE_FT;
      double launchSpeed = Aiming.launchSpeed(distance);
      double targetTicks = Aiming.motorTicksPerSecond(launchSpeed);
      double headingError = hasTarget ? camera.bearingRad() : 0;

      if (shooting) {
        shooter.setVelocity(targetTicks);
      } else {
        shooter.setPower(0);
      }

      boolean speedOk = shooting && targetTicks > 0
          && Math.abs(shooter.getVelocity() - targetTicks) < targetTicks * SPEED_TOLERANCE;
      boolean headingOk = Math.abs(headingError) < HEADING_TOLERANCE;
      boolean ready = speedOk && headingOk;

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
        turn = -Math.max(-MAX_TURN, Math.min(MAX_TURN, headingError * TURN_KP));
      }
      drive(forward, strafe, turn);

      telemetry.addData("intake and servos", intakeOn ? "ON" : "OFF");
      telemetry.addData("logging", logEnabled);
      telemetry.addData("back left power", lastBackLeft);
      telemetry.addData("back right power", lastBackRight);
      telemetry.addData("shooting (R2)", shooting);
      telemetry.addData("ready", ready);
      telemetry.addData("windmill on", windmillOn);
      telemetry.addData("limelight", camera.isConnected() ? "connected" : "NOT FOUND (config name: limelight)");
      telemetry.addData("tags in view", camera.visibleIds());
      telemetry.addData("target locked", hasTarget);
      telemetry.addData("tag id", camera.tagId());
      telemetry.addData("Distance ft", distance);
      telemetry.addData("Launch speed ft/s", launchSpeed);
      telemetry.addData("Target ticks/s", targetTicks);
      telemetry.addData("Actual ticks/s", shooter.getVelocity());
      telemetry.addData("Heading error rad", headingError);
      telemetry.update();
    }

    camera.stop();
  }
}