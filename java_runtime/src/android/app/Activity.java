package android.app;

import android.content.Context;
import android.view.View;

/** Stand-in for the Robot Controller app's screen. It has no views to show: findViewById gives a View that
 *  accepts changes (background color) and does nothing with them. */
public class Activity extends Context {
    public View findViewById(int id) { return new View(); }
    public void runOnUiThread(Runnable action) { action.run(); }
}
