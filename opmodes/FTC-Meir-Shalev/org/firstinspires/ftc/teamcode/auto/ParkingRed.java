/*
 * SUMMARY
 * Autonomous "Parking Red": runs the Parking code (parking.java) for the red alliance.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parking Red", group = "Parking")
public class ParkingRed extends parking {
  @Override
  protected boolean isBlue() {
    return false;
  }
}
