package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * RED autonomous for the goBILDA StarterBot with Mecanum Wheels (BIOBUZZ), using the same hardware
 * names as goBILDA's example TeleOp. It only uses what the kit robot has: drive motor encoders
 * and the Control Hub IMU, so no odometry pods are needed.
 *
 * Start: against the red alliance wall, robot facing into the field (the default red start pose).
 *   1. Drive to the audience wall and square up against it under the red audience-side CELL.
 *      The StarterBot launches out of its BACK, so its front ends up touching the audience wall.
 *   2. Spin the launcher to 1250 ticks/s, then run the windmill to launch all 4 pre-loaded POLLEN.
 *      With 3 NECTAR already in the CELL, that tips the HIVE.
 *   3. Drive back up the field and park in the red LOADING ZONE.
 */
@Autonomous(name = "StarterBot Red Auto", group = "StarterBot", preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
public class StarterBotRedAuto extends LinearOpMode {
    static final double LAUNCHER_TARGET_VELOCITY = 1250;   // ticks/s, same as goBILDA's TeleOp
    static final double LAUNCHER_MIN_VELOCITY = 1200;

    // 19.2:1 Yellow Jacket (537.7 ticks/rev) on 104 mm mecanum wheels
    static final double TICKS_PER_INCH = 537.7 / (104.0 / 25.4 * Math.PI);

    private DcMotor leftFront, rightFront, leftBack, rightBack, intake;
    private DcMotorEx launcher;
    private CRServo windmill;
    private IMU imu;

    @Override
    public void runOpMode() {
        leftFront = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBack = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBack = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = hardwareMap.get(CRServo.class, "windmillServo");
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFront, rightFront, leftBack, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        windmill.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized - StarterBot Red Auto");
        telemetry.update();
        waitForStart();
        imu.resetYaw();                                // 0 = facing into the field (toward blue)

        move(6, 0, 0, 0.5);                            // off the alliance wall, room to turn
        turnTo(-90);                                   // face the audience wall
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);   // spin up while driving
        move(66, 0, -90, 0.7);                         // drive toward the audience wall
        move(0, -44.5, -90, 0.6);                      // strafe left, under the red CELL
        pushForward(0.3, 1.0);                         // square up against the audience wall
        drive(0.1, 0, 0);
        sleep(250);                                    // let the robot settle: a moving robot misses

        // launch: run the windmill (and nudge the intake) while the launcher is at speed
        ElapsedTime shoot = new ElapsedTime();
        while (opModeIsActive() && shoot.seconds() < 2.5) {
            boolean ready = launcher.getVelocity() > LAUNCHER_MIN_VELOCITY;
            windmill.setPower(ready ? 1 : 0);
            intake.setPower(ready ? 0.5 : 0);
            drive(0.1, 0, 0);                          // stay pressed against the wall
            telemetry.addData("Launcher", "%.0f tps %s", launcher.getVelocity(), ready ? "FIRING" : "spinning up");
            telemetry.update();
        }
        windmill.setPower(0);
        intake.setPower(0);
        launcher.setVelocity(0);

        move(-4, 0, -90, 0.5);                         // back off the wall
        move(0, 44, -90, 0.6);                         // strafe right, back toward the red side
        move(-90, 0, -90, 0.8);                        // drive backward up the field
        drive(0, 0, 0);
        while (opModeIsActive()) {
            telemetry.addLine("Parked in the LOADING ZONE");
            telemetry.update();
        }
    }

    private double heading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private int[] ticks() {
        return new int[]{leftFront.getCurrentPosition(), rightFront.getCurrentPosition(),
                leftBack.getCurrentPosition(), rightBack.getCurrentPosition()};
    }

    /**
     * Drive a distance using the drive encoders while holding a heading with the IMU.
     * forwardIn: + forward.  strafeIn: + right.  headingDeg: IMU heading to hold (+ = left / CCW).
     */
    private void move(double forwardIn, double strafeIn, double headingDeg, double maxPower) {
        int[] t0 = ticks();
        double dist = Math.hypot(forwardIn, strafeIn);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 1.0 + dist / 20.0) {
            int[] t = ticks();
            double lf = t[0] - t0[0], rf = t[1] - t0[1], lb = t[2] - t0[2], rb = t[3] - t0[3];
            double fwd = (lf + rf + lb + rb) / 4.0 / TICKS_PER_INCH;
            double str = (lf - rf - lb + rb) / 4.0 / TICKS_PER_INCH;
            double ef = forwardIn - fwd, es = strafeIn - str;
            if (Math.hypot(ef, es) < 0.5) break;
            double k = 0.08;
            double f = ef * k, s = es * k;
            double scale = Math.max(1.0, Math.max(Math.abs(f), Math.abs(s)) / maxPower);
            f /= scale;
            s /= scale;
            double err = AngleUnit.normalizeDegrees(headingDeg - heading());
            double turn = Range.clip(-err * 0.03, -0.4, 0.4);       // drive() turns right for +
            drive(f, s, turn);
            telemetry.addData("Move", "fwd %.1f/%.1f  strafe %.1f/%.1f in", fwd, forwardIn, str, strafeIn);
            telemetry.addData("Heading", "%.1f", heading());
            telemetry.update();
        }
        drive(0, 0, 0);
    }

    private void turnTo(double headingDeg) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 3) {
            double err = AngleUnit.normalizeDegrees(headingDeg - heading());
            if (Math.abs(err) < 1.0) break;
            double turn = Range.clip(-err * 0.02, -0.6, 0.6);
            if (Math.abs(turn) < 0.12) turn = Math.copySign(0.12, turn);
            drive(0, 0, turn);
        }
        drive(0, 0, 0);
    }

    private void pushForward(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) drive(power, 0, 0);
        drive(0, 0, 0);
    }

    /** Same mecanum math as goBILDA's example: forward, strafe right, rotate right (clockwise). */
    void drive(double forward, double strafe, double rotate) {
        double lf = forward + strafe + rotate;
        double rf = forward - strafe - rotate;
        double lb = forward - strafe + rotate;
        double rb = forward + strafe - rotate;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(rf)), Math.max(Math.abs(lb), Math.abs(rb))));
        leftFront.setPower(lf / max);
        rightFront.setPower(rf / max);
        leftBack.setPower(lb / max);
        rightBack.setPower(rb / max);
    }
}
