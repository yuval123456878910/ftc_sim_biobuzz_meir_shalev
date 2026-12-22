package org.firstinspires.ftc.robotcore.external.hardware.camera;

public class CameraManager {
    public CameraName nameFromCameraDirection(BuiltinCameraDirection d) { throw new IllegalArgumentException("the simulator has no phone camera: use a webcam"); }
    public SwitchableCameraName nameForSwitchableCamera(CameraName... names) { return new ftcsim.SimSwitchableCamera(names); }
}
