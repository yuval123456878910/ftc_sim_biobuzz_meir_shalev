package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Java version of the example RED autonomous. This is normal FTC SDK code: the same file works in
 * Android Studio's TeamCode folder.
 *   1. leave the wall
 *   2. drive under the red audience-side CELL using the Pinpoint odometry
 *   3. launch the 4 pre-loaded POLLEN (3 NECTAR + 4 POLLEN tips the HIVE)
 *   4. park in the red LOADING ZONE
 * Field coordinates are inches, origin at the field center, +x toward blue, +y away from the audience.
 */
@Autonomous(name = "Example Red Auto (Java)", group = "Examples", preselectTeleOp = "Example TeleOp (Java)")
public class ExampleRedAutoJava extends LinearOpMode {
    private DcMotor fl, fr, bl, br;
    private GoBildaPinpointDriver odo;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "backLeft");
        br = hardwareMap.get(DcMotor.class, "backRight");
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        Servo hood = hardwareMap.get(Servo.class, "hood");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // tell the odometry where we start, so it reports field coordinates
        odo.setPosition(new Pose2D(DistanceUnit.INCH, -63, 10, AngleUnit.DEGREES, 0));
        feeder.setPosition(0.0);
        hood.setPosition(0.75);

        telemetry.addLine("Java example auto initialized");
        telemetry.update();
        waitForStart();

        flywheel.setPower(0.78);                 // spin up while driving
        goTo(-40, -40, 90);
        goTo(-12.75, -54, 90);                   // under the red audience-side CELL

        for (int i = 0; i < 4; i++) {            // fire the 4 pre-loads
            sleep(450);                          // flywheel back up to speed, feeder back down
            feeder.setPosition(1.0);
            sleep(500);                          // a servo needs ~0.4 s to swing halfway (0.8 s full range)
            feeder.setPosition(0.0);
        }
        flywheel.setPower(0);

        goTo(-45, -50, 0);
        goTo(-45, 36, 0);
        goTo(-58, 36, 0);                        // park in the LOADING ZONE, off the wall
        stopDrive();
        while (opModeIsActive()) {
            telemetry.addLine("Parked");
            telemetry.update();
        }
    }

    /** Field-centric P controller to a pose. */
    private void goTo(double tx, double ty, double headingDeg) {
        ElapsedTime timer = new ElapsedTime();
        double th = Math.toRadians(headingDeg);
        while (opModeIsActive() && timer.seconds() < 5.0) {
            odo.update();
            Pose2D p = odo.getPosition();
            double x = p.getX(DistanceUnit.INCH), y = p.getY(DistanceUnit.INCH), h = p.getHeading(AngleUnit.RADIANS);
            double ex = tx - x, ey = ty - y;
            double eh = AngleUnit.normalizeRadians(th - h);
            if (Math.hypot(ex, ey) < 1.0 && Math.abs(eh) < Math.toRadians(2)) break;
            // field error -> robot frame (forward, left)
            double fwd = ex * Math.cos(h) + ey * Math.sin(h);
            double left = -ex * Math.sin(h) + ey * Math.cos(h);
            double f = Range.clip(fwd * 0.06, -0.8, 0.8);
            double s = Range.clip(left * 0.06, -0.8, 0.8);
            double t = Range.clip(eh * 1.5, -0.6, 0.6);
            drive(f, -s, -t);
            telemetry.addData("Target", "(%.0f, %.0f, %.0f)", tx, ty, headingDeg);
            telemetry.addData("Pose", "(%.1f, %.1f, %.1f)", x, y, Math.toDegrees(h));
            telemetry.update();
        }
        stopDrive();
    }

    /** y = forward, x = strafe right, rx = turn right (clockwise). */
    private void drive(double y, double x, double rx) {
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        fl.setPower((y + x + rx) / d);
        bl.setPower((y - x + rx) / d);
        fr.setPower((y - x - rx) / d);
        br.setPower((y + x - rx) / d);
    }

    private void stopDrive() {
        fl.setPower(0); fr.setPower(0); bl.setPower(0); br.setPower(0);
    }
}
