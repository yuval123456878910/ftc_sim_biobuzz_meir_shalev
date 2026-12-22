package org.firstinspires.ftc.teamcode;

import android.util.Size;
import java.util.List;
import java.util.concurrent.TimeUnit;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.shooting.aiming.Aiming;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name = "Auto Align 33 Fast")
public class AutoAlign33Fast extends LinearOpMode {

    // Tag 32: the moment it is seen, the shooter flywheel spins up (speed from the
    // distance to the tag), and once it is at speed and aimed the windmill fires.
    private static final int TARGET_ID = 32;
    private static final double TAG_SIZE_CM = 10.0;

    private static final double FX = 545.584;
    private static final double FY = 545.584;
    private static final double CX = 350.588;
    private static final double CY = 223.150;

    private static final DcMotor.Direction FL_DIR = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction FR_DIR = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction BL_DIR = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction BR_DIR = DcMotor.Direction.REVERSE;

    private double turnSign = -1.0;
    private static final double TURN_GAIN = 0.025;
    private double maxTurn = 0.40;
    private static final double MIN_TURN = 0.22;
    private static final double TOLERANCE_DEG = 4.0;
    private static final double MAX_FRAME_AGE_S = 0.25;
    private static final double MAX_ALIGN_S = 3.0;

    // ---- Shooter ----
    private static final double SHOOT_HOLD_S = 1.0;      // keep spinning this long after the tag is lost
    private static final double SPEED_TOLERANCE = 0.03;  // at speed = within 3% of the target
    private static final double WINDMILL_POWER = -1.0;
    private static final double INTAKE_POWER = 1.0, SERVO_ON = 1.0, SERVO_STOP = 0.5;
    private static final double CM_PER_FT = 30.48;

    private ExposureControl exposure;
    private String exposureStatus = "Not initialized";
    private boolean lastUp, lastDown, lastLeft;

    private void autoExposure() {
        if (exposure == null) {
            exposureStatus = "Exposure control unavailable";
            return;
        }

        ExposureControl.Mode[] modes = {
                ExposureControl.Mode.ContinuousAuto,
                ExposureControl.Mode.AperturePriority,
                ExposureControl.Mode.Auto
        };

        for (ExposureControl.Mode mode : modes) {
            if (exposure.isModeSupported(mode) && exposure.setMode(mode)) {
                exposureStatus = "Auto: " + mode;
                return;
            }
        }

        exposureStatus = "Auto unavailable; current mode kept";
    }

    private void adjustExposure(int step) {
        if (exposure == null
                || !exposure.isExposureSupported()
                || !exposure.isModeSupported(ExposureControl.Mode.Manual)) {

            exposureStatus = "Manual exposure unavailable";
            return;
        }

        long current = exposure.getExposure(TimeUnit.MILLISECONDS);

        if (current < 1) current = 4;

        long min = Math.max(
                1, exposure.getMinExposure(TimeUnit.MILLISECONDS));

        long max = exposure.getMaxExposure(TimeUnit.MILLISECONDS);

        if (max < min) {
            exposureStatus = "Invalid exposure limits";
            return;
        }

        long value = Math.max(min, Math.min(max, current + step));

        if (exposure.getMode() != ExposureControl.Mode.Manual) {
            if (!exposure.setMode(ExposureControl.Mode.Manual)) {
                exposureStatus = "Manual mode rejected";
                return;
            }

            sleep(50);
        }

        boolean ok = exposure.setExposure(value, TimeUnit.MILLISECONDS);

        exposureStatus = ok
                ? "Manual: " + value + " ms"
                : "Exposure rejected";
    }

    private boolean readExposureButtons() {
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean changed = false;

        if (left && !lastLeft) {
            autoExposure();
            changed = true;
        } else if (up && !lastUp && !down) {
            adjustExposure(1);
            changed = true;
        } else if (down && !lastDown && !up) {
            adjustExposure(-1);
            changed = true;
        }

        lastUp = up;
        lastDown = down;
        lastLeft = left;

        return changed;
    }

    private AprilTagDetection reportTags(
            AprilTagProcessor processor,
            VisionPortal camera) {

        List<AprilTagDetection> tags = processor.getDetections();
        StringBuilder ids = new StringBuilder();
        AprilTagDetection target = null;

        for (AprilTagDetection tag : tags) {
            if (ids.length() > 0) ids.append(", ");
            ids.append(tag.id);

            if (tag.id == TARGET_ID && tag.center != null) {
                target = tag;
            }
        }

        telemetry.addData("Camera", camera.getCameraState());

        telemetry.addData(
                "All IDs",
                ids.length() == 0 ? "NONE" : ids.toString());

        telemetry.addData("Exposure", exposureStatus);

        if (exposure != null && exposure.isExposureSupported()) {
            telemetry.addData(
                    "Actual exposure ms",
                    exposure.getExposure(TimeUnit.MILLISECONDS));
        }

        return target;
    }

    private double bearingOf(AprilTagDetection tag) {
        return Math.toDegrees(
                Math.atan2(CX - tag.center.x, FX));
    }

    private void power(
            DcMotor fl,
            DcMotor fr,
            DcMotor bl,
            DcMotor br,
            double forward,
            double turn) {

        fl.setPower(forward + turn);
        bl.setPower(forward + turn);
        fr.setPower(forward - turn);
        br.setPower(forward - turn);
    }

    @Override
    public void runOpMode() {

        DcMotor fl = hardwareMap.get(
                DcMotor.class, "frontLeft");

        DcMotor fr = hardwareMap.get(
                DcMotor.class, "frontRight");

        DcMotor bl = hardwareMap.get(
                DcMotor.class, "backLeft");

        DcMotor br = hardwareMap.get(
                DcMotor.class, "backRight");

        DcMotor[] motors = {fl, fr, bl, br};

        for (DcMotor motor : motors) {
            motor.setPower(0);
        }

        fl.setDirection(FL_DIR);
        fr.setDirection(FR_DIR);
        bl.setDirection(BL_DIR);
        br.setDirection(BR_DIR);

        for (DcMotor motor : motors) {
            motor.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            motor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE);
        }

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        CRServo windmill = hardwareMap.get(CRServo.class, "windmill");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        Servo servoLeft = hardwareMap.get(Servo.class, "servoLeft");
        Servo servoRight = hardwareMap.get(Servo.class, "servoRight");
        servoRight.setDirection(Servo.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setPower(0);
        windmill.setPower(0);
        intake.setPower(0);
        servoLeft.setPosition(SERVO_STOP);
        servoRight.setPosition(SERVO_STOP);

        AprilTagLibrary tagLibrary =
                new AprilTagLibrary.Builder()
                        .addTag(
                                TARGET_ID,
                                "Tag " + TARGET_ID,
                                TAG_SIZE_CM,
                                DistanceUnit.CM)
                        .build();

        AprilTagProcessor processor =
                new AprilTagProcessor.Builder()
                        .setTagLibrary(tagLibrary)
                        .setLensIntrinsics(FX, FY, CX, CY)
                        .setOutputUnits(
                                DistanceUnit.CM,
                                AngleUnit.DEGREES)
                        .build();

        VisionPortal camera =
                new VisionPortal.Builder()
                        .setCamera(
                                hardwareMap.get(
                                        WebcamName.class,
                                        "Webcam 1"))
                        .setCameraResolution(new Size(640, 480))
                        .setStreamFormat(
                                VisionPortal.StreamFormat.MJPEG)
                        .addProcessor(processor)
                        .build();

        try {
            ElapsedTime cameraTimer = new ElapsedTime();

            while (!isStopRequested()
                    && camera.getCameraState()
                    != VisionPortal.CameraState.STREAMING
                    && cameraTimer.seconds() < 8) {

                telemetry.addData(
                        "Camera", camera.getCameraState());

                telemetry.update();
                sleep(50);
            }

            if (isStopRequested()) return;

            if (camera.getCameraState()
                    != VisionPortal.CameraState.STREAMING) {

                telemetry.addData(
                        "Camera", camera.getCameraState());

                telemetry.addLine("STOP and check webcam.");
                telemetry.update();

                while (!isStopRequested()) {
                    sleep(100);
                }

                return;
            }

            exposure = camera.getCameraControl(
                    ExposureControl.class);

            autoExposure();

            while (opModeInInit()) {

                readExposureButtons();

                AprilTagDetection target =
                        reportTags(processor, camera);

                if (target != null) {
                    telemetry.addData(
                            "Target " + TARGET_ID + " bearing",
                            "%.1f",
                            bearingOf(target));
                }

                telemetry.addLine(
                        "UP brighter | DOWN darker | LEFT auto");

                telemetry.addLine("Motors disabled until START");

                telemetry.update();
                sleep(50);
            }

            waitForStart();

            boolean armed = false;
            boolean released = false;
            boolean previousAlign = false;
            boolean previousTest = false;

            boolean previousArm = gamepad1.y;
            boolean previousRight = gamepad1.dpad_right;
            boolean previousRB = gamepad1.right_bumper;
            boolean previousLB = gamepad1.left_bumper;

            long previousFrame = Long.MIN_VALUE;
            long exposureChangeFrame = Long.MIN_VALUE;
            boolean newFrameSeen = false;

            ElapsedTime frameTimer = new ElapsedTime();
            ElapsedTime alignTimer = new ElapsedTime();
            ElapsedTime testTimer = new ElapsedTime();

            boolean shooting = false;
            boolean feeding = false;
            double shootTicks = 0;
            double tagDistanceFt = 0;
            ElapsedTime seenTimer = new ElapsedTime();

            while (opModeIsActive()) {

                boolean align = gamepad1.a;
                boolean test = gamepad1.b;
                boolean arm = gamepad1.y;
                boolean disarm = gamepad1.x;

                if (!align && !test) {
                    released = true;
                }

                if (align && !previousAlign) {
                    alignTimer.reset();
                }

                if (test && !previousTest) {
                    testTimer.reset();
                }

                if (disarm) {
                    armed = false;
                } else if (arm && !previousArm
                        && !align && !test) {
                    armed = true;
                }

                if (!armed && !align && !test) {

                    if (gamepad1.dpad_right && !previousRight) {
                        turnSign = -turnSign;
                    }

                    if (gamepad1.right_bumper && !previousRB) {
                        maxTurn = Range.clip(
                                maxTurn + 0.05, 0.25, 0.50);
                    }

                    if (gamepad1.left_bumper && !previousLB) {
                        maxTurn = Range.clip(
                                maxTurn - 0.05, 0.25, 0.50);
                    }
                }

                if (gamepad1.dpad_up
                        || gamepad1.dpad_down
                        || gamepad1.dpad_left) {

                    power(fl, fr, bl, br, 0, 0);
                }

                boolean changed = readExposureButtons();

                if (changed) {
                    newFrameSeen = false;
                    exposureChangeFrame = Long.MIN_VALUE;

                    AprilTagDetection old =
                            reportTags(processor, camera);

                    if (old != null) {
                        exposureChangeFrame =
                                old.frameAcquisitionNanoTime;
                    }

                    previousFrame = exposureChangeFrame;
                }

                AprilTagDetection target =
                        reportTags(processor, camera);

                boolean cameraReady =
                        camera.getCameraState()
                                == VisionPortal.CameraState.STREAMING;

                if (!cameraReady || target == null) {

                    newFrameSeen = false;

                } else if (
                        target.frameAcquisitionNanoTime
                                != previousFrame
                                && target.frameAcquisitionNanoTime > 0) {

                    previousFrame =
                            target.frameAcquisitionNanoTime;

                    frameTimer.reset();
                    newFrameSeen = true;
                }

                boolean fresh = cameraReady
                        && target != null
                        && newFrameSeen
                        && frameTimer.seconds() <= MAX_FRAME_AGE_S;

                double forward = 0;
                double turn = 0;

                boolean tuning =
                        gamepad1.dpad_up
                                || gamepad1.dpad_down
                                || gamepad1.dpad_left
                                || gamepad1.dpad_right
                                || gamepad1.right_bumper
                                || gamepad1.left_bumper;

                if (!armed
                        && released
                        && test
                        && !align
                        && !tuning
                        && testTimer.seconds() < 0.7) {

                    forward = 0.30;

                    telemetry.addLine(
                            "WHEEL TEST: use stable stand");

                } else if (fresh) {

                    double bearing = bearingOf(target);

                    telemetry.addData("Target ID", TARGET_ID);

                    telemetry.addData(
                            "Bearing (deg)", "%.1f", bearing);

                    telemetry.addData(
                            "Frame age ms",
                            "%.0f",
                            frameTimer.milliseconds());

                    telemetry.addLine(
                            "Pixel angle used; no distance needed");

                    if (Math.abs(bearing) <= TOLERANCE_DEG) {

                        telemetry.addLine("ALIGNED");

                    } else if (
                            released
                                    && armed
                                    && align
                                    && !test
                                    && !tuning
                                    && alignTimer.seconds() < MAX_ALIGN_S) {

                        double magnitude = Range.clip(
                                Math.abs(bearing) * TURN_GAIN,
                                MIN_TURN,
                                maxTurn);

                        turn = turnSign
                                * Math.copySign(magnitude, bearing);

                        telemetry.addLine("ALIGNING");

                    } else if (!armed) {

                        telemetry.addLine(
                                "DISARMED - press Triangle");

                    } else if (!align) {

                        telemetry.addLine(
                                "Hold Cross to align");

                    } else if (
                            alignTimer.seconds() >= MAX_ALIGN_S) {

                        telemetry.addLine(
                                "TIMEOUT - release Cross, then retry");

                    } else {

                        telemetry.addLine(
                                "Motion inhibited - release other controls");
                    }

                } else {

                    telemetry.addLine(
                            "NO FRESH TARGET " + TARGET_ID + " - STOPPED");
                }

                if (isStopRequested()) break;

                // ---- Shooter: spin up the moment tag 32 is seen ----
                if (fresh && target.ftcPose != null) {
                    tagDistanceFt = target.ftcPose.range / CM_PER_FT;
                    shootTicks = Aiming.motorTicksPerSecond(
                            Aiming.launchSpeed(tagDistanceFt));
                    seenTimer.reset();
                    shooting = true;
                }
                if (shooting && seenTimer.seconds() > SHOOT_HOLD_S) {
                    shooting = false; // tag gone: stop
                }
                shooter.setVelocity(shooting ? shootTicks : 0);

                boolean atSpeed = shooting && shootTicks > 0
                        && Math.abs(shooter.getVelocity() - shootTicks)
                        < shootTicks * SPEED_TOLERANCE;
                boolean aimed = fresh
                        && Math.abs(bearingOf(target)) <= TOLERANCE_DEG;
                // Fire once at speed and aimed; keep firing while the tag stays in view
                feeding = shooting && atSpeed && (aimed || feeding);
                windmill.setPower(feeding ? WINDMILL_POWER : 0);
                intake.setPower(feeding ? INTAKE_POWER : 0);
                servoLeft.setPosition(feeding ? SERVO_ON : SERVO_STOP);
                servoRight.setPosition(feeding ? SERVO_ON : SERVO_STOP);

                telemetry.addData("Shooter",
                        !shooting ? "off (no tag " + TARGET_ID + ")"
                                : feeding ? "FIRING"
                                : atSpeed ? "at speed, waiting to aim"
                                : "spinning up");
                telemetry.addData("Tag distance ft", "%.2f", tagDistanceFt);
                telemetry.addData("Flywheel ticks/s", "%.0f / %.0f",
                        shooter.getVelocity(), shooting ? shootTicks : 0.0);

                power(fl, fr, bl, br, forward, turn);

                telemetry.addData("Armed", armed);
                telemetry.addData("Turn power", "%.2f", turn);
                telemetry.addData("Test power", "%.2f", forward);

                telemetry.addData(
                        "Max turn / sign",
                        "%.2f / %.0f",
                        maxTurn,
                        turnSign);

                telemetry.addData("Cross held", align);

                telemetry.addLine(
                        "B/Circle: stand wheel test (disarmed)");

                telemetry.addLine(
                        "Y/Triangle: arm | X/Square: disarm");

                telemetry.addLine(
                        "A/Cross: hold to align, max 3 sec");

                telemetry.addLine(
                        "D-pad UP/DOWN exposure | LEFT automatic");

                telemetry.addLine(
                        "Disarmed: R1/L1 speed +/- | RIGHT reverses turn");

                telemetry.update();

                previousAlign = align;
                previousTest = test;
                previousArm = arm;
                previousRight = gamepad1.dpad_right;
                previousRB = gamepad1.right_bumper;
                previousLB = gamepad1.left_bumper;

                sleep(20);
            }

        } finally {

            for (DcMotor motor : motors) {
                motor.setPower(0);
            }

            shooter.setPower(0);
            windmill.setPower(0);
            intake.setPower(0);

            camera.close();
        }
    }
}
