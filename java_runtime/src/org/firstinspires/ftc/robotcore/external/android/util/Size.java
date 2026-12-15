package org.firstinspires.ftc.robotcore.external.android.util;

public final class Size {
    private final int width, height;
    public Size(int width, int height) { this.width = width; this.height = height; }
    public int getWidth() { return width; }
    public int getHeight() { return height; }
    @Override public String toString() { return width + "x" + height; }
}
