package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;

public class RevHubOrientationOnRobot implements ImuOrientationOnRobot {
    public enum LogoFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public enum UsbFacingDirection { UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD }
    public RevHubOrientationOnRobot(LogoFacingDirection logo, UsbFacingDirection usb) { }
    public RevHubOrientationOnRobot(Object orientation) { }
    public static org.firstinspires.ftc.robotcore.external.navigation.Orientation xyzOrientation(double x, double y, double z) {
        return new org.firstinspires.ftc.robotcore.external.navigation.Orientation(
                org.firstinspires.ftc.robotcore.external.navigation.AxesReference.EXTRINSIC,
                org.firstinspires.ftc.robotcore.external.navigation.AxesOrder.XYZ,
                org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES, (float) x, (float) y, (float) z, 0);
    }
    public static org.firstinspires.ftc.robotcore.external.navigation.Quaternion zyxOrientation(double z, double y, double x) {
        return new org.firstinspires.ftc.robotcore.external.navigation.Quaternion();
    }
}
