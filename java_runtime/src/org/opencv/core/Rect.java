package org.opencv.core;

public class Rect {
    public int x, y, width, height;
    public Rect() { }
    public Rect(int x, int y, int width, int height) { this.x = x; this.y = y; this.width = width; this.height = height; }
    public int area() { return width * height; }
}
