package android.graphics;

/** Paint for the (missing) preview: keeps the settings, draws nothing. measureText is a rough width. */
public class Paint {
    public enum Style { FILL, STROKE, FILL_AND_STROKE }
    public enum Align { LEFT, CENTER, RIGHT }
    private float textSize = 12;
    private int color;
    private Style style = Style.FILL;
    public Paint() { }
    public Paint(int flags) { }
    public void setColor(int c) { color = c; }
    public int getColor() { return color; }
    public void setAntiAlias(boolean b) { }
    public void setTypeface(Typeface t) { }
    public void setTextSize(float s) { textSize = s; }
    public float getTextSize() { return textSize; }
    public float measureText(String s) { return s == null ? 0 : s.length() * textSize * 0.55f; }
    public void setStyle(Style s) { style = s; }
    public Style getStyle() { return style; }
    public void setStrokeWidth(float w) { }
    public void setTextAlign(Align a) { }
    public void setAlpha(int a) { }
}
