package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Java version of the example TeleOp: field-centric mecanum drive + intake + launcher.
 * Keyboard when no gamepad is plugged in: W/A/S/D drive, arrows turn, K=A L=B J=X I=Y,
 * Q/E bumpers, Z/C triggers, T/G/F/H dpad.
 */
@TeleOp(name = "Example TeleOp (Java)", group = "Examples")
public class ExampleTeleOpJava extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor fr = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor bl = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor br = hardwareMap.get(DcMotor.class, "backRight");
        // left side motors are mirrored on the robot, same as a real chassis
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        Servo hood = hardwareMap.get(Servo.class, "hood");
        DistanceSensor front = hardwareMap.get(DistanceSensor.class, "frontDistance");
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        double hoodPos = 0.55;
        boolean flywheelOn = false, fieldCentric = true;

        telemetry.addLine("Ready - press START");
        telemetry.update();
        waitForStart();
        imu.resetYaw();
        feeder.setPosition(0.0);

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            if (gamepad1.backWasPressed()) fieldCentric = !fieldCentric;
            if (gamepad1.startWasPressed()) imu.resetYaw();

            if (fieldCentric) {
                double h = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                double rotX = x * Math.cos(-h) - y * Math.sin(-h);
                double rotY = x * Math.sin(-h) + y * Math.cos(-h);
                x = rotX;
                y = rotY;
            }

            double slow = gamepad1.left_trigger > 0.5 ? 0.4 : 1.0;
            double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            fl.setPower((y + x + rx) / d * slow);
            bl.setPower((y - x + rx) / d * slow);
            fr.setPower((y - x - rx) / d * slow);
            br.setPower((y + x - rx) / d * slow);

            // intake: right bumper in, left bumper out
            if (gamepad1.right_bumper) intake.setPower(1.0);
            else if (gamepad1.left_bumper) intake.setPower(-1.0);
            else intake.setPower(0.0);

            // launcher: Y toggles the flywheel, A feeds, dpad up/down = hood angle
            if (gamepad1.yWasPressed()) flywheelOn = !flywheelOn;
            flywheel.setPower(flywheelOn ? 0.85 : 0.0);
            feeder.setPosition(gamepad1.a ? 1.0 : 0.0);
            if (gamepad1.dpad_up) hoodPos = Math.min(1.0, hoodPos + 0.01);
            if (gamepad1.dpad_down) hoodPos = Math.max(0.0, hoodPos - 0.01);
            hood.setPosition(hoodPos);

            telemetry.addData("Field centric", fieldCentric);
            telemetry.addData("Heading", "%.1f deg", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("Flywheel", "%s (%.0f tps)", flywheelOn ? "ON" : "off", flywheel.getVelocity());
            telemetry.addData("Hood", "%.2f", hoodPos);
            telemetry.addData("Front distance", "%.1f in", front.getDistance(DistanceUnit.INCH));
            telemetry.update();
        }
    }
}
