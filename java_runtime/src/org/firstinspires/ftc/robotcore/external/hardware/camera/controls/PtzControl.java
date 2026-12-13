package org.firstinspires.ftc.robotcore.external.hardware.camera.controls;

/** Pan / tilt / zoom. Accepted, has no effect in the simulator. */
public interface PtzControl extends CameraControl {
    class PanTiltHolder { public int pan; public int tilt; }
    PanTiltHolder getPanTilt();
    boolean setPanTilt(PanTiltHolder panTilt);
    PanTiltHolder getMinPanTilt();
    PanTiltHolder getMaxPanTilt();
    int getZoom();
    boolean setZoom(int zoom);
    int getMinZoom();
    int getMaxZoom();
}
