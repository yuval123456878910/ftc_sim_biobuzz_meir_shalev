/*
 * SUMMARY
 * Simple autonomous driving with all 4 mecanum wheels:
 * encoders for distance, the Control Hub IMU for turning.
 * Motor directions must match controller/auto.java (check with debug "Motor Test").
 *  - driveFeet(ft):        drive straight forward (or back if negative) a number of feet
 *  - turnDegrees(deg):     turn in place, positive = left (counter-clockwise)
 *  - distanceFt(a, b):     feet between two ArenaGrid points
 *  - angleDiff(a, b):      smallest angle from b to a, in -180..180 degrees
 * Before competition: check TICKS_PER_REV, WHEEL_DIAMETER_IN and the hub orientation.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class AutoDrive {
  // ---- CHECK ON THE ROBOT ----
  private static final double TICKS_PER_REV = 537.7;   // goBILDA 312 rpm motor
  private static final double WHEEL_DIAMETER_IN = 4.09; // goBILDA 104 mm wheel
  private static final double POWER = 0.5;
  // Control Hub mounted flat, logo up (USB direction does not matter for yaw when flat)
  private static final RevHubOrientationOnRobot HUB = new RevHubOrientationOnRobot(
      RevHubOrientationOnRobot.LogoFacingDirection.UP,
      RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
  // ----------------------------
  private static final double TICKS_PER_FT = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN / 12.0);
  private static final double TURN_KP = 0.01;       // power per degree of error
  private static final double TURN_MIN = 0.15;      // enough power to actually move
  private static final double TURN_TOLERANCE = 1.5; // degrees

  private final LinearOpMode op;
  private final DcMotor[] left, right, all; // all 4 mecanum wheels
  private final IMU imu;

  public AutoDrive(LinearOpMode op) {
    this.op = op;
    // Same names and directions as the Main Controller (left forward, right reversed)
    left = new DcMotor[] {motor("frontLeft", false), motor("backLeft", false)};
    right = new DcMotor[] {motor("frontRight", true), motor("backRight", true)};
    all = new DcMotor[] {left[0], left[1], right[0], right[1]};
    imu = op.hardwareMap.get(IMU.class, "imu");
    imu.initialize(new IMU.Parameters(HUB));
    imu.resetYaw();
  }

  /** Drive straight. Positive = forward. Waits until all 4 wheels arrive. */
  public void driveFeet(double ft) {
    int ticks = (int) Math.round(ft * TICKS_PER_FT);
    for (DcMotor m : all) {
      m.setTargetPosition(m.getCurrentPosition() + ticks);
      m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
      m.setPower(POWER);
    }
    while (op.opModeIsActive() && anyBusy()) {
      op.idle();
    }
    stop();
  }

  /** Turn in place. Positive = left (counter-clockwise). Slows down near the target. */
  public void turnDegrees(double deg) {
    double target = yaw() + deg;
    for (DcMotor m : all) {
      m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    double error;
    while (op.opModeIsActive() && Math.abs(error = angleDiff(target, yaw())) > TURN_TOLERANCE) {
      double power = Math.signum(error) * Math.min(POWER, Math.max(TURN_MIN, Math.abs(error) * TURN_KP));
      setPower(left, -power);
      setPower(right, power);
    }
    stop();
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

  /** Get a drive motor, set its direction, brake when stopped, reset its encoder. */
  private DcMotor motor(String name, boolean reversed) {
    DcMotor m = op.hardwareMap.get(DcMotor.class, name);
    m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
    m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    return m;
  }

  private boolean anyBusy() {
    for (DcMotor m : all) {
      if (m.isBusy()) return true;
    }
    return false;
  }

  private static void setPower(DcMotor[] motors, double power) {
    for (DcMotor m : motors) {
      m.setPower(power);
    }
  }

  private void stop() {
    setPower(all, 0);
  }
}
