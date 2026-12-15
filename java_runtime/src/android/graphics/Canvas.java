package android.graphics;

/** Driver Station camera preview drawing: the simulator has no preview stream, so drawing does nothing. */
public class Canvas {
    public int getWidth() { return 640; }
    public int getHeight() { return 480; }
    public void drawRect(float l, float t, float r, float b, Paint p) { }
    public void drawText(String s, float x, float y, Paint p) { }
    public void drawLine(float x0, float y0, float x1, float y1, Paint p) { }
    public void drawCircle(float x, float y, float r, Paint p) { }
}
