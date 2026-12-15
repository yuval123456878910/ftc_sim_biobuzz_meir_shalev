package org.opencv.imgproc;

import org.opencv.core.Mat;
import org.opencv.core.MatAccess;
import org.opencv.core.Size;

/** The OpenCV image calls a vision processor uses, on the simulator's measured frames (see org.opencv.core.Mat). */
public final class Imgproc {
    public static final int COLOR_RGB2GRAY = 7, COLOR_RGBA2GRAY = 11, COLOR_BGR2GRAY = 6, COLOR_RGB2HSV = 41,
            COLOR_RGBA2RGB = 1;

    public static void cvtColor(Mat src, Mat dst, int code) {
        MatAccess.gray(src, dst, code == COLOR_RGB2GRAY || code == COLOR_RGBA2GRAY || code == COLOR_BGR2GRAY);
    }
    public static void GaussianBlur(Mat src, Mat dst, Size k, double sigma) { src.copyTo(dst); }
    public static void blur(Mat src, Mat dst, Size k) { src.copyTo(dst); }
    public static void Laplacian(Mat src, Mat dst, int depth) { MatAccess.edges(src, dst); }
}
