package org.opencv.core;

public class RotatedRect {
    public Point center = new Point(); public Size size = new Size(); public double angle = 0;
    public RotatedRect() { }
    public RotatedRect(Point c, Size s, double a) { center = c; size = s; angle = a; }
}
