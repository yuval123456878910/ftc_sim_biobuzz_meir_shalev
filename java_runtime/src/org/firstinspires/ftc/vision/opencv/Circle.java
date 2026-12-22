package org.firstinspires.ftc.vision.opencv;

import org.opencv.core.Point;

public class Circle {
    private final Point center; private final float radius;
    public Circle(Point center, float radius) { this.center = center; this.radius = radius; }
    public Point getCenter() { return center; }
    public float getX() { return (float) center.x; }
    public float getY() { return (float) center.y; }
    public float getRadius() { return radius; }
}
