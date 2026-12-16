package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "Drive Main")
public class Main extends LinearOpMode {
    private DcMotor frontLeft, frontRight;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");

        frontRight.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        drive(0.6, 0);
        sleep(1000);
        stopMotors();

        drive(0.5, 0.5);
        sleep(1000);
        stopMotors();
    }

    private void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
    }

    private void drive(double forward, double turn) {
        double left = forward + turn;
        double right = forward - turn;

        double max = Math.max(Math.abs(left), Math.abs(right));
        if (max > 1.0) {
            left /= max;
            right /= max;
        }

        frontLeft.setPower(left);
        frontRight.setPower(right);
    }
}
