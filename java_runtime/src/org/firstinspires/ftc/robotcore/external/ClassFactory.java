package org.firstinspires.ftc.robotcore.external;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraManager;

public class ClassFactory {
    private static final ClassFactory ONE = new ClassFactory();
    public static ClassFactory getInstance() { return ONE; }
    public CameraManager getCameraManager() { return new CameraManager(); }
}
