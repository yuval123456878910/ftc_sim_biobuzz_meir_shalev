package org.firstinspires.ftc.teamcode.shooting.aiming;

import android.util.Size;
import org.firstinspires.ftc.teamcode.shooting.TagCamera;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "Qr Main", group = "Utility")
public class Qr extends LinearOpMode {

  public static double robotX = 0;
  public static double robotY = 0;
  public static double robotYaw = 0;

  @Override
  public void runOpMode() {
    boolean useWebcam = true;
    int width = TagCamera.CAM_WIDTH;
    int height = TagCamera.CAM_HEIGHT;

    AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder();
    tagBuilder.setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary());
    tagBuilder.setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS);
    AprilTagProcessor tagProcessor = tagBuilder.build();

    VisionPortal.Builder portalBuilder = new VisionPortal.Builder();
    if (useWebcam) {
      portalBuilder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
    } else {
      portalBuilder.setCamera(BuiltinCameraDirection.BACK);
    }
    portalBuilder.addProcessor(tagProcessor);
    portalBuilder.setCameraResolution(new Size(width, height));
    VisionPortal portal = portalBuilder.build();

    DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
    shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
    DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
    frontRight.setDirection(DcMotor.Direction.REVERSE);

    waitForStart();

    while (opModeIsActive()) {
      List<AprilTagDetection> detections = tagProcessor.getDetections();
      if (!detections.isEmpty()) {
        AprilTagDetection d = detections.get(0);
        if (d.robotPose != null) {
          robotX = d.robotPose.getPosition().x / 12.0;
          robotY = d.robotPose.getPosition().y / 12.0;
          robotYaw = d.robotPose.getOrientation().getYaw(AngleUnit.RADIANS);
        }
      }

      double distance = Aiming.distanceToHive(robotX, robotY);
      double speed = Aiming.launchSpeed(distance);
      double ticks = Aiming.motorTicksPerSecond(speed);
      double turn = Aiming.headingError(robotX, robotY, robotYaw);

      if (gamepad1.right_bumper) {
        shooter.setVelocity(ticks);
      } else {
        shooter.setVelocity(0);
      }

      double y = -gamepad1.left_stick_y;
      double rx = gamepad1.right_stick_x;
      if (gamepad1.left_bumper) {
        rx = -Math.max(-0.6, Math.min(0.6, turn * 1.5));
      }
      frontLeft.setPower(y + rx);
      frontRight.setPower(y - rx);

      telemetry.addData("Camera Status", portal.getCameraState());
      telemetry.addData("Robot X ft", robotX);
      telemetry.addData("Robot Y ft", robotY);
      telemetry.addData("Robot Yaw rad", robotYaw);
      telemetry.addData("Distance ft", distance);
      telemetry.addData("Launch speed ft/s", speed);
      telemetry.addData("Target ticks/s", ticks);
      telemetry.addData("Actual ticks/s", shooter.getVelocity());
      telemetry.addData("Turn error rad", turn);
      telemetry.update();
    }
  }
}