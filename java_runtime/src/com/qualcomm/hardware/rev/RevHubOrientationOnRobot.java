package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;

public class RevHubOrientationOnRobot implements ImuOrientationOnRobot {
    public enum LogoFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public enum UsbFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public RevHubOrientationOnRobot(LogoFacingDirection logo, UsbFacingDirection usb) { }
    public RevHubOrientationOnRobot(Object orientation) { }
}
