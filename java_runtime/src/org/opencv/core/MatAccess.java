package org.opencv.core;

/** Simulator internals (not OpenCV API). */
public final class MatAccess {
    public static void gray(Mat src, Mat dst, boolean toGray) {
        dst.copyFrom(src);
        if (toGray) {
            double g = (src.mean[0] + src.mean[1] + src.mean[2]) / 3.0;
            dst.channels = 1;
            dst.mean = new double[]{g, 0, 0, 0};
        }
    }
    public static void edges(Mat src, Mat dst) {
        dst.copyFrom(src);
        dst.edges = true;
        dst.mean = new double[]{0, 0, 0, 0};
    }
}
