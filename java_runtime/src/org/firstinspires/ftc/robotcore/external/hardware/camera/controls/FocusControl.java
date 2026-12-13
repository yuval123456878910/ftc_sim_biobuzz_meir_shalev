package org.firstinspires.ftc.robotcore.external.hardware.camera.controls;

/** Lens focus. Accepted, has no effect in the simulator (the picture is always sharp). */
public interface FocusControl extends CameraControl {
    enum Mode { Unknown, Auto, ContinuousAuto, Macro, Infinity, Fixed }
    Mode getMode();
    boolean setMode(Mode mode);
    boolean isModeSupported(Mode mode);
    double getMinFocusLength();
    double getMaxFocusLength();
    double getFocusLength();
    boolean setFocusLength(double focusLength);
    boolean isFocusLengthSupported();
}
