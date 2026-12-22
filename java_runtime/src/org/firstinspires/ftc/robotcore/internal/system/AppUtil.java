package org.firstinspires.ftc.robotcore.internal.system;

import android.content.Context;
import java.io.File;

public class AppUtil {
    /** Files the code saves go to a folder in the computer's temporary folder, not to a robot. */
    public static final File ROOT_FOLDER = new File(System.getProperty("java.io.tmpdir"), "ftcsim_files");
    public static final File FIRST_FOLDER = new File(ROOT_FOLDER, "FIRST");
    public static final File ROBOT_SETTINGS = new File(FIRST_FOLDER, "settings");
    public static final File ROBOT_DATA_DIR = new File(FIRST_FOLDER, "data");
    private static final AppUtil ONE = new AppUtil();
    public static AppUtil getInstance() { return ONE; }
    public static Context getDefContext() { return new android.app.Activity(); }
    public android.app.Activity getActivity() { return new android.app.Activity(); }
    public File getSettingsFile(String name) {
        File f = new File(name);
        if (!f.isAbsolute()) { ROBOT_SETTINGS.mkdirs(); f = new File(ROBOT_SETTINGS, name); }
        return f;
    }
    public void showToast(Object layer, String text) { }
}
