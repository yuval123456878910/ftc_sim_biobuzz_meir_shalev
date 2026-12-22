package org.firstinspires.ftc.vision.opencv;

import org.opencv.core.Scalar;

public class ColorRange {
    public static final ColorRange BLUE = of(16, 0, 155, 255, 127, 255), RED = of(32, 176, 0, 255, 255, 132),
            YELLOW = of(32, 128, 0, 255, 170, 120), GREEN = of(32, 50, 118, 255, 105, 145),
            ARTIFACT_GREEN = of(32, 50, 118, 255, 105, 145), ARTIFACT_PURPLE = of(32, 135, 135, 255, 155, 169);
    private static ColorRange of(int a, int b, int c, int d, int e, int f) { return new ColorRange(ColorSpace.YCrCb, new Scalar(a, b, c), new Scalar(d, e, f)); }
    protected final ColorSpace colorSpace;
    protected final Scalar min, max;
    public ColorRange(ColorSpace colorSpace, Scalar min, Scalar max) { this.colorSpace = colorSpace; this.min = min; this.max = max; }
}
