package org.firstinspires.ftc.vision;

import android.graphics.Canvas;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.opencv.core.Mat;

/** A processor in a VisionPortal. Your own processors get each camera frame of the simulated camera (as a Mat
 *  that carries the picture's measured brightness and sharpness, see org.opencv.core.Mat). */
public interface VisionProcessor {
    default void init(int width, int height, CameraCalibration calibration) { }
    default Object processFrame(Mat frame, long captureTimeNanos) { return null; }
    default void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx,
                             float scaleCanvasDensity, Object userContext) { }
}
