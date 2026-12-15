package org.firstinspires.ftc.robotcore.internal.camera.calibration;

/** Lens values the SDK hands a VisionProcessor's init() (the simulator passes null, like a camera without
 *  a calibration in the SDK's list). */
public class CameraCalibration {
    public float focalLengthX, focalLengthY, principalPointX, principalPointY;
}
