/*
 * SUMMARY
 * Simple autonomous driving: encoders for distance, the Control Hub IMU for turning.
 *  - driveFeet(ft):        drive straight forward (or back if negative) a number of feet
 *  - strafeFeet(ft):       slide sideways WITHOUT turning, positive = right (mecanum wheels)
 *  - turnDegrees(deg):     turn in place, positive = left (counter-clockwise)
 *  - distanceFt(a, b):     feet between two ArenaGrid points
 *  - angleDiff(a, b):      smallest angle from b to a, in -180..180 degrees
 *  - power(fwd, turn):     raw drive power (turn positive = left), for camera searching
 *  - heading():            IMU yaw in degrees
 * Drives all 4 mecanum wheels (names / directions from DriveMotors, same as the Main Controller).
 * Before competition: check TICKS_PER_REV, WHEEL_DIAMETER_IN and DriveMotors.HUB.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.drive.DriveMotors;

public class AutoDrive {
  // ---- CHECK ON THE ROBOT ----
  private static final double TICKS_PER_REV = 537.7;   // goBILDA 312 rpm motor
  private static final double WHEEL_DIAMETER_IN = 4.09; // goBILDA 104 mm wheel
  private static final double POWER = 0.5;
  /** Strafing slips: the robot slid LESS than asked? Raise this (1.1 = ask the wheels for 10% more). */
  private static final double STRAFE_SCALE = 1.1;
  // The Control Hub mounting (IMU) is set in DriveMotors.HUB
  // ----------------------------
  private static final double TICKS_PER_FT = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN / 12.0);
  private static final double TURN_KP = 0.01;       // power per degree of error
  private static final double TURN_MIN = 0.15;      // enough power to actually move
  private static final double TURN_TOLERANCE = 0.75; // degrees (small, so aiming is precise)
  private static final double TURN_TIMEOUT_S = 3;    // never get stuck wobbling around the target
  // Drive time limit: 1 s + this many seconds per foot (about 2x the expected time at POWER 0.5),
  // so one stuck wheel can never freeze the whole autonomous
  private static final double DRIVE_BASE_S = 1.0;
  private static final double DRIVE_S_PER_FT = 0.75;

  private final LinearOpMode op;
  private final DcMotor[] left, right, all;
  private final IMU imu;

  public AutoDrive(LinearOpMode op) {
    this.op = op;
    // Names and directions come from DriveMotors = exactly the same as the Main Controller
    DriveMotors wheels = new DriveMotors(op.hardwareMap);
    left = new DcMotor[] {wheels.frontLeft, wheels.backLeft};
    right = new DcMotor[] {wheels.frontRight, wheels.backRight};
    all = wheels.all();
    for (DcMotor m : all) {
      m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
      m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
    imu = wheels.imu; // already set up and zeroed by DriveMotors
  }

  /** Drive straight. Positive = forward. Waits until all wheels arrive. */
  public void driveFeet(double ft) {
    int ticks = (int) Math.round(ft * TICKS_PER_FT);
    run(ticks, ticks, ticks, ticks);
  }

  /**
   * Slide sideways without turning. Positive = right. Mecanum wheels slip while strafing, so
   * the distance is only roughly right: measure the position again afterwards if it matters.
   */
  public void strafeFeet(double ft) {
    int ticks = (int) Math.round(ft * TICKS_PER_FT * STRAFE_SCALE);
    run(ticks, -ticks, -ticks, ticks); // same wheel pattern as DriveMotors.drive(strafe)
  }

  /** Move every wheel by its own number of ticks (front left, front right, back left, back right). */
  private void run(int... ticks) {
    if (!op.opModeIsActive()) return;
    int most = 0;
    for (int t : ticks) most = Math.max(most, Math.abs(t));
    double end = op.getRuntime() + DRIVE_BASE_S + DRIVE_S_PER_FT * most / TICKS_PER_FT;
    for (int i = 0; i < all.length; i++) {
      all[i].setTargetPosition(all[i].getCurrentPosition() + ticks[i]);
      all[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
      all[i].setPower(POWER);
    }
    while (op.opModeIsActive() && busy() && op.getRuntime() < end) {
      op.idle();
    }
    stop();
  }

  /** Turn in place. Positive = left (counter-clockwise). Slows down near the target. */
  public void turnDegrees(double deg) {
    double target = yaw() + deg;
    double end = op.getRuntime() + TURN_TIMEOUT_S;
    double error;
    while (op.opModeIsActive() && op.getRuntime() < end
        && Math.abs(error = angleDiff(target, yaw())) > TURN_TOLERANCE) {
      power(0, Math.signum(error) * Math.min(POWER, Math.max(TURN_MIN, Math.abs(error) * TURN_KP)));
    }
    stop();
  }

  /** Raw power (wheel speed control). turn positive = left (counter-clockwise). */
  public void power(double forward, double turn) {
    if (all[0].getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
      for (DcMotor m : all) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    for (DcMotor m : left) m.setPower(forward - turn);
    for (DcMotor m : right) m.setPower(forward + turn);
  }

  /** IMU yaw in degrees, positive = left. */
  public double heading() {
    return yaw();
  }

  /** Feet between two grid points {letterFt, numberFt}. */
  public static double distanceFt(float[] from, float[] to) {
    return Math.hypot(to[0] - from[0], to[1] - from[1]);
  }

  /** Smallest angle to go from b to a, in degrees (-180..180). */
  public static double angleDiff(double a, double b) {
    double d = (a - b) % 360;
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    return d;
  }

  private double yaw() {
    return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
  }

  public void stop() {
    for (DcMotor m : all) m.setPower(0);
  }

  private boolean busy() {
    for (DcMotor m : all) if (m.isBusy()) return true;
    return false;
  }
}
