package org.opencv.core;

/** The OpenCV Core calls a vision processor uses, on the simulator's measured frames (see Mat). */
public final class Core {
    public static Scalar mean(Mat m) { return new Scalar(m.mean.clone()); }

    public static void meanStdDev(Mat m, MatOfDouble mean, MatOfDouble stddev) {
        if (m.edges) {
            mean.fromArray(0.0);
            stddev.fromArray(m.edgeSpread);
        } else {
            int n = Math.max(1, m.channels);
            double[] mv = new double[n], sv = new double[n];
            for (int i = 0; i < n; i++) mv[i] = m.mean[Math.min(i, 3)];
            mean.fromArray(mv);
            stddev.fromArray(sv);
        }
    }
}
