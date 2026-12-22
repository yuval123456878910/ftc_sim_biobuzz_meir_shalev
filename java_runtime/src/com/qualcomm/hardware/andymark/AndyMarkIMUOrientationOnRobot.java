package com.qualcomm.hardware.andymark;

import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

public class AndyMarkIMUOrientationOnRobot implements ImuOrientationOnRobot {
    public enum LogoFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public enum I2cPortFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public AndyMarkIMUOrientationOnRobot(LogoFacingDirection logo, I2cPortFacingDirection i2c) { }
    public AndyMarkIMUOrientationOnRobot(Object orientation) { }
    public static Orientation xyzOrientation(double x, double y, double z) {
        return com.qualcomm.hardware.rev.RevHubOrientationOnRobot.xyzOrientation(x, y, z);
    }
}
