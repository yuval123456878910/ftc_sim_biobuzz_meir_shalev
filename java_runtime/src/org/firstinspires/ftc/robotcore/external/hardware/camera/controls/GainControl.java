package org.firstinspires.ftc.robotcore.external.hardware.camera.controls;

/** Sensor gain (brightness). Accepted, has no effect in the simulator. */
public interface GainControl extends CameraControl {
    int getMinGain();
    int getMaxGain();
    int getGain();
    boolean setGain(int gain);
}
