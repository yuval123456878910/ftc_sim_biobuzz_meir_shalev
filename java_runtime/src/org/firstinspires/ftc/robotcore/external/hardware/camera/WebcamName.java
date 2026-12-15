package org.firstinspires.ftc.robotcore.external.hardware.camera;

import com.qualcomm.robotcore.hardware.HardwareDevice;

public interface WebcamName extends CameraName, HardwareDevice {
    boolean isAttached();
    /** Picture sizes and frame rates the webcam offers. */
    CameraCharacteristics getCameraCharacteristics();
}
