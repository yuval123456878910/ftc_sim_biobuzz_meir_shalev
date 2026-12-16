/*
 * SUMMARY
 * "Windmill Test": measures how fast the windmill turns, so "turn 520 degrees" is really 520.
 * The windmill is a continuous servo with no encoder: the robot can only run it for a TIME.
 * Put a piece of tape on one blade so you can count turns. Gamepad 1:
 *   B = spin for exactly 5 seconds. Count the turns: turns x 72 = Shooter.WINDMILL_DEG_PER_S.
 *   dpad up / down = change the number by 10 (only until the app restarts).
 *   A = one feed, like in the match (Shooter.FEED_DEG = 520 degrees = 1 turn + a bit less
 *       than half). Turned too far -> raise the number. Not far enough -> lower it.
 * When A is right, WRITE the number into Shooter.WINDMILL_DEG_PER_S and upload again.
 * Check it once more with balls inside: a loaded windmill turns a little slower.
 */
package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Windmill Test", group = "Test")
public class WindmillTest extends LinearOpMode {
  private static final double MEASURE_S = 5;

  @Override
  public void runOpMode() {
    Shooter shooter = new Shooter(this);
    telemetry.addLine("B = spin 5 s (count turns), A = one feed, dpad up/down = speed number");
    telemetry.update();
    waitForStart();

    while (opModeIsActive()) {
      if (gamepad1.dpadUpWasPressed()) Shooter.WINDMILL_DEG_PER_S += 10;
      if (gamepad1.dpadDownWasPressed()) {
        Shooter.WINDMILL_DEG_PER_S = Math.max(10, Shooter.WINDMILL_DEG_PER_S - 10);
      }
      if (gamepad1.bWasPressed()) shooter.feed(MEASURE_S * Shooter.WINDMILL_DEG_PER_S); // = 5 s
      if (gamepad1.aWasPressed()) shooter.feed(Shooter.FEED_DEG);

      telemetry.addData("WINDMILL_DEG_PER_S", "%.0f", Shooter.WINDMILL_DEG_PER_S);
      telemetry.addData("One feed", "%.0f deg = %.2f s", Shooter.FEED_DEG,
          Shooter.FEED_DEG / Shooter.WINDMILL_DEG_PER_S);
      telemetry.addLine("B: count the turns in 5 s -> turns x 72 = the number");
      telemetry.addLine("A: must turn 1 turn + a bit less than half (520 deg)");
      telemetry.update();
    }
    shooter.close();
  }
}
