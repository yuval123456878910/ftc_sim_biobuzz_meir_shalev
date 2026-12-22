package android.view;

/** A view on the Robot Controller app's screen. The simulator has no such screen: changes are kept only. */
public class View {
    private int backgroundColor;   // kept, never drawn
    public boolean post(Runnable action) { action.run(); return true; }
    public void setBackgroundColor(int color) { backgroundColor = color; }
    public void setVisibility(int visibility) { }
    public static final int VISIBLE = 0, INVISIBLE = 4, GONE = 8;
}
