/*
 * SUMMARY
 * Autonomous "Parking Blue": runs the Parking code (parking.java) for the blue alliance.
 */
package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parking Blue", group = "Parking")
public class ParkingBlue extends parking {
  @Override
  protected boolean isBlue() {
    return true;
  }
}
