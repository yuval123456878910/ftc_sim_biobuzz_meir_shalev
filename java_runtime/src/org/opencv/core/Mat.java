package org.opencv.core;

/**
 * The simulator's camera frames are not sent pixel by pixel. A Mat carries what was measured on the simulated
 * camera picture (in Python, with real OpenCV): its size, average color, and the spread of the sharpness
 * (Laplacian) of its middle part. The OpenCV calls below pass these along, so code like
 * "mean brightness" or "gray -> GaussianBlur -> Laplacian -> meanStdDev" gets the same numbers OpenCV gives on
 * that picture.
 */
public class Mat {
    int rows, cols, channels = 3;
    double[] mean = {0, 0, 0, 0};
    double edgeSpread = 0;            // std of the Laplacian of the (blurred, gray) middle half
    boolean edges = false;            // this Mat is a Laplacian result: its std is edgeSpread

    public Mat() { }
    public Mat(int rows, int cols, int type) { this.rows = rows; this.cols = cols; channels = type >= 16 ? (type >= 24 ? 4 : 3) : 1; }

    /** Made by the simulator for each camera frame. */
    public static Mat simFrame(int cols, int rows, double r, double g, double b, double edgeSpread) {
        Mat m = new Mat();
        m.cols = cols; m.rows = rows; m.channels = 3;
        m.mean = new double[]{r, g, b, 0};
        m.edgeSpread = edgeSpread;
        return m;
    }

    void copyFrom(Mat o) {
        rows = o.rows; cols = o.cols; channels = o.channels; mean = o.mean.clone(); edgeSpread = o.edgeSpread; edges = o.edges;
    }

    public int rows() { return rows; }
    public int cols() { return cols; }
    public int width() { return cols; }
    public int height() { return rows; }
    public int channels() { return channels; }
    public boolean empty() { return rows == 0 || cols == 0; }
    public Size size() { return new Size(cols, rows); }
    public long total() { return (long) rows * cols; }

    public Mat submat(Rect r) {
        Mat m = new Mat();
        m.copyFrom(this);
        m.rows = r.height; m.cols = r.width;
        return m;
    }
    public Mat submat(int rowStart, int rowEnd, int colStart, int colEnd) {
        return submat(new Rect(colStart, rowStart, colEnd - colStart, rowEnd - rowStart));
    }
    public Mat clone() { Mat m = new Mat(); m.copyFrom(this); return m; }
    public void copyTo(Mat dst) { dst.copyFrom(this); }
    public void release() { }
}
