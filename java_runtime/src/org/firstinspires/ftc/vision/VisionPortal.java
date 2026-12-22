package org.firstinspires.ftc.vision;

import android.util.Size;
import ftcsim.SimVision;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;

public abstract class VisionPortal {
    public static final int DEFAULT_VIEW_CONTAINER_ID = 0;
    public enum StreamFormat { YUY2, MJPEG }
    public enum CameraState { OPENING_CAMERA_DEVICE, CAMERA_DEVICE_READY, STARTING_STREAM, STREAMING, STOPPING_STREAM, CLOSING_CAMERA_DEVICE, CAMERA_DEVICE_CLOSED, ERROR }
    public enum MultiPortalLayout { VERTICAL, HORIZONTAL }

    public static VisionPortal easyCreateWithDefaults(CameraName camera, VisionProcessor... processors) {
        Builder b = new Builder().setCamera(camera);
        for (VisionProcessor p : processors) b.addProcessor(p);
        return b.build();
    }

    public static VisionPortal easyCreateWithDefaults(org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection camera, VisionProcessor... processors) {
        throw new IllegalArgumentException("the simulator has no phone camera: use a webcam");
    }

    public static int[] makeMultiPortalView(int n, MultiPortalLayout layout) { return new int[n]; }

    public static class Builder {
        private CameraName camera;
        private final java.util.List<VisionProcessor> processors = new java.util.ArrayList<>();
        public Builder setCamera(CameraName camera) { this.camera = camera; return this; }
        public Builder setCamera(int cameraDirection) { return this; }
        public Builder setCamera(org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection d) { return this; }
        public Builder setStreamFormat(StreamFormat f) { return this; }
        public Builder enableLiveView(boolean b) { return this; }
        public Builder setAutoStopLiveView(boolean b) { return this; }
        public Builder setAutoStartStreamOnBuild(boolean b) { return this; }
        public Builder setLiveViewContainerId(int id) { return this; }
        private Size size;
        public Builder setCameraResolution(Size s) { size = s; return this; }
        public Builder setShowStatsOverlay(boolean b) { return this; }
        public Builder addProcessor(VisionProcessor p) { processors.add(p); return this; }
        public Builder addProcessors(VisionProcessor... ps) { for (VisionProcessor p : ps) processors.add(p); return this; }
        public VisionPortal build() {
            if (camera == null) throw new IllegalStateException("VisionPortal.Builder: you must set a camera");
            return new SimVision.Portal(camera, processors, size);
        }
    }

    public abstract void setProcessorEnabled(VisionProcessor processor, boolean enabled);
    public abstract boolean getProcessorEnabled(VisionProcessor processor);
    public abstract CameraState getCameraState();
    public abstract void saveNextFrameRaw(String filename);
    public abstract void stopStreaming();
    public abstract void resumeStreaming();
    public abstract void stopLiveView();
    public abstract void resumeLiveView();
    public abstract float getFps();
    public abstract CameraName getActiveCamera();
    public abstract void setActiveCamera(org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName webcamName);
    public abstract void close();
    /** ExposureControl, GainControl, FocusControl, WhiteBalanceControl or PtzControl (null for anything else). */
    public abstract <T extends org.firstinspires.ftc.robotcore.external.hardware.camera.controls.CameraControl> T getCameraControl(Class<T> controlType);
}
