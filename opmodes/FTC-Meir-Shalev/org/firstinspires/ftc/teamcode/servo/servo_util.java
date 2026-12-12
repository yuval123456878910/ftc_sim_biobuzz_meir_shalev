package org.firstinspires.ftc.teamcode.servo;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Utility(name = "servo (Blocks to Java)")
public class servo_util extends LinearOpMode {

  private Servo servo_1;
  private Servo servo_3;
  private Servo servo_2;
  private Servo servo_4;
  private Servo servo_5;

  /**
   * This sample contains the bare minimum Blocks for any regular OpMode. The 3 blue Comment
   * Blocks show where to place Initialization code (runs once, after touching the DS INIT
   * button, and before touching the DS Start arrow), Run code (runs once, after touching
   * Start), and Loop code (runs repeatedly while the OpMode is active, namely not Stopped).
   */
  @Override
  public void runOpMode() {
    servo_1 = hardwareMap.get(Servo.class, "servo_1");
    servo_3 = hardwareMap.get(Servo.class, "servo_3");
    servo_2 = hardwareMap.get(Servo.class, "servo_2");
    servo_4 = hardwareMap.get(Servo.class, "servo_4");
    servo_5 = hardwareMap.get(Servo.class, "servo_5");

    waitForStart();
  }

  /**
   * Describe this function...
   */
  private double degToPules(double deg) {
    double delta;
    double pules;

    delta = deg / 0.09;
    pules = delta + 500;
    return pules;
  }

  /**
   * Describe this function...
   */
  private void setServo_1(double pules) {
    setPulseWidth(servo_1, pules);
  }

  /**
   * Describe this function...
   */
  private void setServo_3(double pules) {
    setPulseWidth(servo_3, pules);
  }

  /**
   * Describe this function...
   */
  private void setServo_2(double pules) {
    setPulseWidth(servo_2, pules);
  }

  /**
   * Describe this function...
   */
  private void setServo_4(double pules) {
    setPulseWidth(servo_4, pules);
  }

  /**
   * Describe this function...
   */
  private void setServo_5(double pules) {
    setPulseWidth(servo_5, pules);
  }

  /** Pulse range that degToPules uses: 0 deg = 500 us, 180 deg = 2500 us. */
  private static final double MIN_PULSE_US = 500;
  private static final double MAX_PULSE_US = 2500;

  /** Servo has no setPulseWidth, so turn the pulse width (us) into a 0..1 position. */
  private static void setPulseWidth(Servo servo, double pules) {
    if (servo instanceof ServoImplEx) {
      ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(MIN_PULSE_US, MAX_PULSE_US));
    }
    double position = (pules - MIN_PULSE_US) / (MAX_PULSE_US - MIN_PULSE_US);
    servo.setPosition(Math.max(0, Math.min(1, position)));
  }
}
