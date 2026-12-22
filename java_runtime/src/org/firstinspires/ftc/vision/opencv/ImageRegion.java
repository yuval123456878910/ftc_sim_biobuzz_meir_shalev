package org.firstinspires.ftc.vision.opencv;

public class ImageRegion {
    protected final double left, top, right, bottom;
    private ImageRegion(double l, double t, double r, double b) { left = l; top = t; right = r; bottom = b; }
    public static ImageRegion asImageCoordinates(int l, int t, int r, int b) { return new ImageRegion(l, t, r, b); }
    public static ImageRegion asUnityCenterCoordinates(double l, double t, double r, double b) { return new ImageRegion(l, t, r, b); }
    public static ImageRegion entireFrame() { return new ImageRegion(-1, 1, 1, -1); }
}
