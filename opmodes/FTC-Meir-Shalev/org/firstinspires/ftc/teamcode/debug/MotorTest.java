/*
 * SUMMARY
 * "Motor Test": finds which drive wheel does not work.
 * Hold a button on gamepad 1 to spin ONE wheel forward at low power:
 *   A = frontLeft   B = frontRight   X = backLeft   Y = backRight
 * Telemetry shows each wheel's encoder ticks:
 *  - ticks do not change        -> motor / cable / port / configuration problem
 *  - wheel spins backwards      -> flip its direction (here, controller/auto.java, auto/AutoDrive.java)
 *  - a different wheel spins    -> motor is plugged into the wrong port
 */
package org.firstinspires.ftc.teamcode.debug;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Motor Test", group = "Test")
public class MotorTest extends LinearOpMode {
  private static final double TEST_POWER = 0.3;
  private static final String[] NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
  private static final String[] BUTTONS = {"A", "B", "X", "Y"};

  @Override
  public void runOpMode() {
    // Same names and directions as the Main Controller
    DcMotor[] motors = new DcMotor[4];
    for (int i = 0; i < 4; i++) {
      motors[i] = hardwareMap.get(DcMotor.class, NAMES[i]);
      motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
      motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    motors[0].setDirection(DcMotor.Direction.FORWARD);
    motors[1].setDirection(DcMotor.Direction.REVERSE);
    motors[2].setDirection(DcMotor.Direction.FORWARD);
    motors[3].setDirection(DcMotor.Direction.FORWARD); // backRight: REVERSE spun it backwards

    waitForStart();
    while (opModeIsActive()) {
      boolean[] pressed = {gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y};
      for (int i = 0; i < 4; i++) {
        motors[i].setPower(pressed[i] ? TEST_POWER : 0);
        telemetry.addData(BUTTONS[i] + " " + NAMES[i],
            "%s  ticks: %d", pressed[i] ? "SPINNING" : "stopped", motors[i].getCurrentPosition());
      }
      telemetry.addLine("Hold A / B / X / Y. Each wheel should spin FORWARD and its ticks go UP.");
      telemetry.update();
    }
  }
}
