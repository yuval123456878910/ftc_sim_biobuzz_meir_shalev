package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Shows the front and left wall distances on the Driver Station. Works during INIT too. */
@TeleOp(name = "Wall Distance Test", group = "Test")
public class WallDistanceTest extends LinearOpMode {

  @Override
  public void runOpMode() {
    WallDistance walls = new WallDistance(hardwareMap);

    while (opModeInInit() || opModeIsActive()) {
      telemetry.addData("front sensor found", walls.hasFrontSensor());
      telemetry.addData("left sensor found", walls.hasLeftSensor());
      telemetry.addData("front wall", show(walls.frontFt()));
      telemetry.addData("left wall", show(walls.leftFt()));
      telemetry.update();
    }
  }

  private static String show(double ft) {
    if (ft == WallDistance.NO_READING) {
      return "no reading (farther than 2 m?)";
    }
    return String.format("%.2f ft  (%.1f in)", ft, ft * 12);
  }
}
