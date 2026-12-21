/*
 * SUMMARY
 * The 4 mecanum drive wheels + the IMU in ONE place, so the Main Controller and every
 * autonomous agree on which way each wheel spins and which way the robot is facing.
 *  - drive(forward, strafe, turn): mecanum mix. forward + = ahead, strafe + = right,
 *                                  turn + = clockwise (right). No wheel ever goes above 1.
 *      FIELD-CENTRIC (fieldCentric = true): "ahead" means AWAY FROM THE DRIVER, whatever way
 *      the robot is turned. Stick up = robot goes up the field, even when it faces sideways.
 *      "Away from the driver" = the way the robot faced at INIT, or when resetHeading() ran
 *      (Main Controller: point the robot away from you and press Options / Start).
 *  - heading():      IMU heading in degrees, + = turned left (counter-clockwise)
 *  - resetHeading(): "the robot faces up the field right now"
 *  - stop()
 * A wheel spins backwards? Run "Wheel Test" (TeleOp list, Test group). It spins one wheel at a
 * time and tells you which one is wrong. Flip ONLY that wheel's line below.
 */
package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DriveMotors {
  // ---- CHECK WITH "Wheel Test": every wheel must roll FORWARD on power + ----
  // Both back wheels spun the wrong way (robot didn't drive straight): flipped both.
  public static final DcMotor.Direction FRONT_LEFT = DcMotor.Direction.FORWARD;
  public static final DcMotor.Direction FRONT_RIGHT = DcMotor.Direction.REVERSE;
  public static final DcMotor.Direction BACK_LEFT = DcMotor.Direction.REVERSE;
  public static final DcMotor.Direction BACK_RIGHT = DcMotor.Direction.REVERSE;
  /**
   * How the Control Hub is mounted (flat, logo up; USB direction doesn't matter when flat).
   * Check: turn the robot LEFT by hand, the heading on telemetry must go UP. If it goes down
   * or barely moves, this is wrong and field-centric driving will be wrong too.
   */
  public static final RevHubOrientationOnRobot HUB = new RevHubOrientationOnRobot(
      RevHubOrientationOnRobot.LogoFacingDirection.UP,
      RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
  /** Start in field-centric mode? (Main Controller: Y / triangle switches it in the match.) */
  public static final boolean FIELD_CENTRIC = true;
  /** Strafing slower than driving forward (normal for mecanum)? Try 1.1. */
  public static final double STRAFE_BOOST = 1.0;
  // ----------------------------------------------------------------------------

  public final DcMotor frontLeft, frontRight, backLeft, backRight;
  public final IMU imu;
  /** true = stick directions are field directions, false = robot directions. */
  public boolean fieldCentric = FIELD_CENTRIC;

  public DriveMotors(HardwareMap hardwareMap) {
    frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
    frontRight = hardwareMap.get(DcMotor.class, "frontRight");
    backLeft = hardwareMap.get(DcMotor.class, "backLeft");
    backRight = hardwareMap.get(DcMotor.class, "backRight");
    frontLeft.setDirection(FRONT_LEFT);
    frontRight.setDirection(FRONT_RIGHT);
    backLeft.setDirection(BACK_LEFT);
    backRight.setDirection(BACK_RIGHT);
    // The run mode stays from the LAST op mode: after an autonomous the wheels can still be in
    // RUN_TO_POSITION and would not spin from the sticks. Plain power mode here, every time
    // (AutoDrive sets its own mode after this).
    for (DcMotor m : all()) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    imu = hardwareMap.get(IMU.class, "imu");
    imu.initialize(new IMU.Parameters(HUB));
    imu.resetYaw(); // the way the robot faces at INIT = "up the field"
  }

  /** All 4 wheels: front left, front right, back left, back right. */
  public DcMotor[] all() {
    return new DcMotor[] {frontLeft, frontRight, backLeft, backRight};
  }

  /** IMU heading in degrees, + = turned left (counter-clockwise) since the last reset. */
  public double heading() {
    return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
  }

  /** From now on, the way the robot faces = "up the field". */
  public void resetHeading() {
    imu.resetYaw();
  }

  /** forward + = ahead, strafe + = right, turn + = clockwise. Reads the IMU if field-centric. */
  public void drive(double forward, double strafe, double turn) {
    drive(forward, strafe, turn, fieldCentric ? heading() : 0);
  }

  /** Same, with a heading (degrees) you already read this loop (saves a slow IMU read). */
  public void drive(double forward, double strafe, double turn, double headingDeg) {
    if (fieldCentric) {
      // Turn the stick direction by -heading: field "up" -> robot directions.
      // Robot turned 90 deg left + stick up -> the robot must go to ITS right.
      double h = Math.toRadians(headingDeg);
      double robotStrafe = strafe * Math.cos(h) + forward * Math.sin(h);
      double robotForward = -strafe * Math.sin(h) + forward * Math.cos(h);
      strafe = robotStrafe;
      forward = robotForward;
    }
    strafe *= STRAFE_BOOST;

    double fl = forward + strafe + turn;
    double fr = forward - strafe - turn;
    double bl = forward - strafe + turn;
    double br = forward + strafe - turn;

    // Scale ALL wheels down together (same direction, nothing above 1)
    double d = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
    frontLeft.setPower(fl / d);
    frontRight.setPower(fr / d);
    backLeft.setPower(bl / d);
    backRight.setPower(br / d);
  }

  public void stop() {
    frontLeft.setPower(0);
    frontRight.setPower(0);
    backLeft.setPower(0);
    backRight.setPower(0);
  }
}
