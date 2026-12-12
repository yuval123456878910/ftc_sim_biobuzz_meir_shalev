package com.qualcomm.robotcore.util;

public final class RobotLog {
    private RobotLog() { }
    private static void w(String level, String msg) { System.err.println("[" + level + "] " + msg); }
    public static void v(String m) { w("V", m); }
    public static void d(String m) { w("D", m); }
    public static void i(String m) { w("I", m); }
    public static void ww(String tag, String m) { w("W", tag + ": " + m); }
    public static void w(String m) { w("W", m); }
    public static void e(String m) { w("E", m); }
    public static void v(String f, Object... a) { v(String.format(f, a)); }
    public static void d(String f, Object... a) { d(String.format(f, a)); }
    public static void i(String f, Object... a) { i(String.format(f, a)); }
    public static void e(String f, Object... a) { e(String.format(f, a)); }
    public static void vv(String tag, String f, Object... a) { v(tag + ": " + String.format(f, a)); }
    public static void dd(String tag, String f, Object... a) { d(tag + ": " + String.format(f, a)); }
    public static void ii(String tag, String f, Object... a) { i(tag + ": " + String.format(f, a)); }
    public static void ee(String tag, String f, Object... a) { e(tag + ": " + String.format(f, a)); }
    public static void ee(String tag, Throwable t, String m) { e(tag + ": " + m + " " + t); }
    public static void addGlobalWarningMessage(String m) { w("W", m); }
}
