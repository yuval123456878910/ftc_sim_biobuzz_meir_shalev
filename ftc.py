"""Import this in your OpModes:   from ftc import *

Gives you FTC SDK style classes (DcMotor, Servo, IMU, DistanceSensor, ColorSensor, TouchSensor,
GoBildaPinpointDriver, VisionPortal, AprilTagProcessor, ...) plus LinearOpMode / OpMode and the
@Autonomous / @TeleOp decorators.  Units: DistanceUnit.INCH / CM / MM / METER, AngleUnit.DEGREES / RADIANS.
"""
from sim.hardware import (AngleUnit, AprilTagDetection, AprilTagProcessor, ColorSensor, CRServo,  # noqa: F401
                          DcMotor, DcMotorEx, DcMotorSimple, DistanceSensor, DistanceUnit, ElapsedTime,
                          Gamepad, GoBildaPinpointDriver, HardwareMap, IMU, NormalizedColorSensor,
                          NormalizedRGBA, Pose2D, Range, RevColorSensorV3, RevHubOrientationOnRobot,
                          Servo, Telemetry, TouchSensor, VisionPortal, WebcamName, ExposureControl)
from sim.opmode import Autonomous, Disabled, LinearOpMode, OpMode, TeleOp  # noqa: F401
