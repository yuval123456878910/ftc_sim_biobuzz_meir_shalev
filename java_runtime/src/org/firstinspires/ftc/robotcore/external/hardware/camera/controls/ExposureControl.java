package org.firstinspires.ftc.robotcore.external.hardware.camera.controls;

import java.util.concurrent.TimeUnit;

/** Exposure time. In the simulator a manual exposure sets how much the picture blurs while the robot moves. */
public interface ExposureControl extends CameraControl {
    enum Mode { Unknown, Auto, Manual, ShutterPriority, AperturePriority, ContinuousAuto }
    Mode getMode();
    boolean setMode(Mode mode);
    boolean isModeSupported(Mode mode);
    long getMinExposure(TimeUnit unit);
    long getMaxExposure(TimeUnit unit);
    long getExposure(TimeUnit unit);
    boolean setExposure(long duration, TimeUnit unit);
    boolean isExposureSupported();
    boolean getAePriority();
    boolean setAePriority(boolean priority);
}
