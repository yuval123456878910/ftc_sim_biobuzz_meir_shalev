package org.firstinspires.ftc.teamcode.debug;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareDevice;

/**
 * Lists every device in the ACTIVE robot configuration: its name (in [brackets], so extra
 * spaces are visible) and its type. Use it when you get "Unable to find a hardware device".
 */
@TeleOp(name = "List Hardware", group = "Test")
public class ListHardware extends LinearOpMode {

  @Override
  public void runOpMode() {
    while (opModeInInit() || opModeIsActive()) {
      for (HardwareDevice device : hardwareMap.getAll(HardwareDevice.class)) {
        for (String name : hardwareMap.getNamesOf(device)) {
          telemetry.addData("[" + name + "]", device.getClass().getSimpleName());
        }
      }
      telemetry.update();
    }
  }
}
