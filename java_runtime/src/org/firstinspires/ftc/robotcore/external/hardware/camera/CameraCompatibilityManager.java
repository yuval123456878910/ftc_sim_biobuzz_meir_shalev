package org.firstinspires.ftc.robotcore.external.hardware.camera;

/** Workarounds for real USB webcams: accepted, the simulated camera needs none. */
public class CameraCompatibilityManager {
    public enum Quirk { AVOID_LIB_USB_RESET_DEVICE }
    private static final CameraCompatibilityManager ONE = new CameraCompatibilityManager();
    public static CameraCompatibilityManager getInstance() { return ONE; }
    public CameraCompatibilityManager addQuirk(int vendorId, int productId, Quirk quirk) { return this; }
}
