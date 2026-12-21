package android.content;

import android.content.res.Resources;

/** Stand-in for the Robot Controller app's context (hardwareMap.appContext). */
public class Context {
    private final Resources resources = new Resources();
    public Resources getResources() { return resources; }
    public String getPackageName() { return "com.qualcomm.ftcrobotcontroller"; }
}
