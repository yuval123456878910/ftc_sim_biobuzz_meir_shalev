package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Reads how far the robot is from the walls with the two REV 2m distance sensors:
 *  - front senso.r: on the front of the intake, looks at the wall in front of the robot
 *  - left sensor:  on the left of the intake, looks at the wall on the left
 *
 * Distances are from each SENSOR face to the wall, in feet.
 * Only distances - this does not calculate X / Y.
 */
public class WallDistance {
  /** Names in the Driver Station robot configuration. */
  // Must match the I2C device names in the robot configuration EXACTLY (capitals and spelling).
  public static final String FRONT_NAME = "FrontDistanceSencor";
  public static final String LEFT_NAME = "LeftDinstanceSensor";

  /** The REV sensor is only reliable up to 2 m. Anything farther = "no wall". */
  public static final double MAX_RANGE_CM = 200;
  public static final double MAX_RANGE_FT = MAX_RANGE_CM / 30.48; // 2 m = 6.56 ft

  /** Returned when there is no good reading (too far, nothing seen, or sensor missing). */
  public static final double NO_READING = -1;

  private final DistanceSensor front;
  private final DistanceSensor left;

  public WallDistance(HardwareMap hardwareMap) {
    this(hardwareMap.tryGet(DistanceSensor.class, FRONT_NAME),
        hardwareMap.tryGet(DistanceSensor.class, LEFT_NAME));
  }

  /** Give the sensors directly (used by the tests with fake sensors). Either may be null. */
  WallDistance(DistanceSensor front, DistanceSensor left) {
    this.front = front;
    this.left = left;
  }

  /** Feet from the front sensor to the wall in front, or NO_READING. */
  public double frontFt() {
    return read(front);
  }

  /** Feet from the left sensor to the wall on the left, or NO_READING. */
  public double leftFt() {
    return read(left);
  }

  public boolean hasFrontSensor() { return front != null; }
  public boolean hasLeftSensor() { return left != null; }

  private static double read(DistanceSensor sensor) {
    if (sensor == null) {
      return NO_READING;
    }
    // Check the limit in cm (no unit conversion yet, so exactly 2 m is not lost to rounding)
    double cm = sensor.getDistance(DistanceUnit.CM);
    // Out of range the sensor returns a huge number (about 8 m), or NaN
    if (Double.isNaN(cm) || cm <= 0 || cm > MAX_RANGE_CM) {
      return NO_READING;
    }
    return cm / 30.48; // Return var in feet instead of cm
  }
}
