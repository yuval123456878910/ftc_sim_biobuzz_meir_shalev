/*
 * SUMMARY
 * "Wheel Test": finds the wheel that spins the wrong way. Put the robot on a box (wheels in
 * the air), then on gamepad 1 hold:
 *   L1 (left bumper)  = front LEFT      R1 (right bumper)  = front RIGHT
 *   L2 (left trigger) = back LEFT       R2 (right trigger) = back RIGHT
 *   A = all 4 together (they must ALL roll forward, like the robot driving ahead)
 * Every wheel must roll FORWARD (the top of the wheel moves toward the front of the robot).
 * One rolls backwards? Flip ONLY its line in DriveMotors.java (FORWARD <-> REVERSE).
 * The ticks should count UP while a wheel is held; stuck at 0 = encoder cable unplugged.
 */
package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Wheel Test", group = "Test")
public class WheelTest extends LinearOpMode {
  private static final double POWER = 0.3;
  private static final String[] NAMES = {"front LEFT ", "front RIGHT", "back LEFT  ", "back RIGHT "};
  private static final String[] BUTTONS = {"L1", "R1", "L2", "R2"};

  @Override
  public void runOpMode() {
    DriveMotors drive = new DriveMotors(hardwareMap);
    DcMotor[] wheels = drive.all();
    for (DcMotor m : wheels) {
      m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
      m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    telemetry.addLine("Robot on a box! Hold L1 / R1 / L2 / R2 = one wheel, A = all 4");
    telemetry.update();
    waitForStart();

    while (opModeIsActive()) {
      boolean[] held = {
          gamepad1.left_bumper, gamepad1.right_bumper,
          gamepad1.left_trigger > 0.5, gamepad1.right_trigger > 0.5};
      for (int i = 0; i < 4; i++) {
        wheels[i].setPower(held[i] || gamepad1.a ? POWER : 0);
      }

      telemetry.addLine("Every wheel must roll FORWARD. Wrong one -> flip it in DriveMotors.java");
      for (int i = 0; i < 4; i++) {
        telemetry.addData(BUTTONS[i] + " " + NAMES[i], "%s  ticks %d  (set to %s)",
            wheels[i].getPower() != 0 ? "SPINNING" : "stopped ",
            wheels[i].getCurrentPosition(), wheels[i].getDirection());
      }
      telemetry.update();
    }
    drive.stop();
  }
}
