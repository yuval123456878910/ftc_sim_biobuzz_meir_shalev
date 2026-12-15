package org.opencv.core;

public class MatOfDouble extends Mat {
    double[] values = {0};
    public MatOfDouble() { }
    public MatOfDouble(double... v) { values = v.clone(); }
    public double[] toArray() { return values.clone(); }
    public void fromArray(double... v) { values = v.clone(); }
}
