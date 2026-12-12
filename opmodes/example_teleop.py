"""Example TeleOp: field-centric mecanum drive + intake + launcher.

Keyboard (when no gamepad is plugged in):
  W/A/S/D = left stick (drive / strafe)   Left/Right arrows = right stick x (turn)
  K = A   L = B   J = X   I = Y   Q = left bumper   E = right bumper
  Z = left trigger   C = right trigger   T/G/F/H = dpad up/down/left/right
"""
import math

from ftc import *


@TeleOp(name="Example TeleOp")
class ExampleTeleOp(LinearOpMode):
    def runOpMode(self):
        fl = self.hardwareMap.get(DcMotor, "frontLeft")
        fr = self.hardwareMap.get(DcMotor, "frontRight")
        bl = self.hardwareMap.get(DcMotor, "backLeft")
        br = self.hardwareMap.get(DcMotor, "backRight")
        # left side motors are mirrored on the robot, same as a real chassis
        fl.setDirection(DcMotorSimple.Direction.REVERSE)
        bl.setDirection(DcMotorSimple.Direction.REVERSE)

        intake = self.hardwareMap.get(DcMotor, "intake")
        flywheel = self.hardwareMap.get(DcMotorEx, "flywheel")
        feeder = self.hardwareMap.get(Servo, "feeder")
        hood = self.hardwareMap.get(Servo, "hood")
        imu = self.hardwareMap.get(IMU, "imu")
        front = self.hardwareMap.get(DistanceSensor, "frontDistance")

        hood_pos = 0.55
        flywheel_on = False
        field_centric = True

        self.telemetry.addLine("Ready - press START")
        self.telemetry.update()
        self.waitForStart()
        imu.resetYaw()
        feeder.setPosition(0.0)

        while self.opModeIsActive():
            g = self.gamepad1
            y = -g.left_stick_y
            x = g.left_stick_x
            rx = g.right_stick_x

            if g.backWasPressed():
                field_centric = not field_centric
            if g.startWasPressed():
                imu.resetYaw()

            if field_centric:
                # the driver stands in the alliance area; robot heading 0 = facing into the field
                h = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)
                x, y = x * math.cos(-h) - y * math.sin(-h), x * math.sin(-h) + y * math.cos(-h)

            slow = 0.4 if g.left_trigger > 0.5 else 1.0
            d = max(abs(y) + abs(x) + abs(rx), 1.0)
            fl.setPower((y + x + rx) / d * slow)
            bl.setPower((y - x + rx) / d * slow)
            fr.setPower((y - x - rx) / d * slow)
            br.setPower((y + x - rx) / d * slow)

            # intake: right bumper in, left bumper out
            if g.right_bumper:
                intake.setPower(1.0)
            elif g.left_bumper:
                intake.setPower(-1.0)
            else:
                intake.setPower(0.0)

            # launcher: Y toggles the flywheel, A feeds one ball, dpad up/down = hood angle
            if g.yWasPressed():
                flywheel_on = not flywheel_on
            flywheel.setPower(0.85 if flywheel_on else 0.0)
            feeder.setPosition(1.0 if g.a else 0.0)
            if g.dpad_up:
                hood_pos = min(1.0, hood_pos + 0.01)
            if g.dpad_down:
                hood_pos = max(0.0, hood_pos - 0.01)
            hood.setPosition(hood_pos)

            self.telemetry.addData("Field centric", field_centric)
            self.telemetry.addData("Heading", "%.1f deg", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES))
            self.telemetry.addData("Flywheel", "%s (%.0f tps)", "ON" if flywheel_on else "off", flywheel.getVelocity())
            self.telemetry.addData("Hood", "%.2f", hood_pos)
            self.telemetry.addData("Front distance", "%.1f in", front.getDistance(DistanceUnit.INCH))
            self.telemetry.update()
