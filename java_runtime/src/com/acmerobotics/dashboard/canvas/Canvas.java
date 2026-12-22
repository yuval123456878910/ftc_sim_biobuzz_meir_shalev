package com.acmerobotics.dashboard.canvas;

public class Canvas {
    public Canvas strokeCircle(double x, double y, double r) { return this; }
    public Canvas fillCircle(double x, double y, double r) { return this; }
    public Canvas strokePolygon(double[] x, double[] y) { return this; }
    public Canvas fillPolygon(double[] x, double[] y) { return this; }
    public Canvas strokePolyline(double[] x, double[] y) { return this; }
    public Canvas strokeLine(double x1, double y1, double x2, double y2) { return this; }
    public Canvas fillRect(double x, double y, double w, double h) { return this; }
    public Canvas strokeRect(double x, double y, double w, double h) { return this; }
    public Canvas fillText(String t, double x, double y, String font, double theta) { return this; }
    public Canvas setFill(String c) { return this; }
    public Canvas setStroke(String c) { return this; }
    public Canvas setStrokeWidth(int w) { return this; }
    public Canvas setAlpha(double a) { return this; }
    public Canvas setRotation(double r) { return this; }
    public Canvas setTranslation(double x, double y) { return this; }
    public Canvas setScale(double x, double y) { return this; }
    public void clear() { }
}
