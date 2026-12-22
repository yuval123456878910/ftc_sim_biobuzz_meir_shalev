package com.qualcomm.robotcore.hardware;

/** Gamepad state, refreshed by the simulator every physics step. */
public class Gamepad {
    public volatile float left_stick_x, left_stick_y, right_stick_x, right_stick_y, left_trigger, right_trigger;
    public volatile boolean a, b, x, y, left_bumper, right_bumper, dpad_up, dpad_down, dpad_left, dpad_right,
            start, back, guide, left_stick_button, right_stick_button;
    public volatile boolean cross, circle, square, triangle, options, share, ps, touchpad;
    public int id = 1;
    /** PS4 / PS5 touchpad: the simulator has none, so no finger is ever on it. */
    public volatile boolean touchpad_finger_1, touchpad_finger_2;
    public volatile float touchpad_finger_1_x, touchpad_finger_1_y, touchpad_finger_2_x, touchpad_finger_2_y;
    /** Triggers as buttons (pressed past half way, like the SDK's edge detection). */
    public volatile boolean left_trigger_pressed, right_trigger_pressed;
    public static final int RUMBLE_DURATION_CONTINUOUS = -1, LED_DURATION_CONTINUOUS = -1;
    private final boolean[] trigDown = new boolean[2], trigUp = new boolean[2];

    /** Rumble and light effects are accepted; the simulator doesn't play them. */
    public static class RumbleEffect {
        public static class Builder {
            public Builder addStep(double rumble1, double rumble2, int durationMs) { return this; }
            public RumbleEffect build() { return new RumbleEffect(); }
        }
    }
    public static class LedEffect {
        public static class Builder {
            public Builder addStep(double r, double g, double b, int durationMs) { return this; }
            public Builder setRepeating(boolean repeating) { return this; }
            public LedEffect build() { return new LedEffect(); }
        }
    }
    public void runRumbleEffect(RumbleEffect e) { }
    public void runLedEffect(LedEffect e) { }
    public boolean leftTriggerWasPressed() { return take(trigDown, 0); }
    public boolean rightTriggerWasPressed() { return take(trigDown, 1); }
    public boolean leftTriggerWasReleased() { return take(trigUp, 0); }
    public boolean rightTriggerWasReleased() { return take(trigUp, 1); }
    public boolean touchpadWasPressed() { return false; }
    public boolean touchpadWasReleased() { return false; }
    public boolean optionsWasReleased() { return startWasReleased(); }
    public boolean shareWasReleased() { return backWasReleased(); }
    public boolean psWasReleased() { return guideWasReleased(); }
    public void resetEdgeDetection() {
        java.util.Arrays.fill(pressed, false); java.util.Arrays.fill(released, false);
        java.util.Arrays.fill(trigDown, false); java.util.Arrays.fill(trigUp, false);
    }

    private final boolean[] prev = new boolean[15];
    private final boolean[] pressed = new boolean[15];
    private final boolean[] released = new boolean[15];

    /** "lx,ly,rx,ry,lt,rt,b0..b14" from the simulator. */
    public void update(String csv) {
        String[] f = csv.split(",");
        left_stick_x = Float.parseFloat(f[0]);
        left_stick_y = Float.parseFloat(f[1]);
        right_stick_x = Float.parseFloat(f[2]);
        right_stick_y = Float.parseFloat(f[3]);
        left_trigger = Float.parseFloat(f[4]);
        right_trigger = Float.parseFloat(f[5]);
        boolean lt = left_trigger > 0.5f, rt = right_trigger > 0.5f;
        if (lt != left_trigger_pressed) (lt ? trigDown : trigUp)[0] = true;
        if (rt != right_trigger_pressed) (rt ? trigDown : trigUp)[1] = true;
        left_trigger_pressed = lt; right_trigger_pressed = rt;
        boolean[] v = new boolean[15];
        for (int i = 0; i < 15; i++) {
            v[i] = f[6 + i].equals("1");
            if (v[i] && !prev[i]) pressed[i] = true;
            if (!v[i] && prev[i]) released[i] = true;
            prev[i] = v[i];
        }
        a = v[0]; b = v[1]; x = v[2]; y = v[3]; left_bumper = v[4]; right_bumper = v[5];
        dpad_up = v[6]; dpad_down = v[7]; dpad_left = v[8]; dpad_right = v[9];
        start = v[10]; back = v[11]; guide = v[12]; left_stick_button = v[13]; right_stick_button = v[14];
        cross = a; circle = b; square = x; triangle = y; options = start; share = back; ps = guide;
    }

    private boolean take(boolean[] s, int i) { boolean r = s[i]; s[i] = false; return r; }

    public boolean aWasPressed() { return take(pressed, 0); }
    public boolean bWasPressed() { return take(pressed, 1); }
    public boolean xWasPressed() { return take(pressed, 2); }
    public boolean yWasPressed() { return take(pressed, 3); }
    public boolean crossWasPressed() { return aWasPressed(); }
    public boolean circleWasPressed() { return bWasPressed(); }
    public boolean squareWasPressed() { return xWasPressed(); }
    public boolean triangleWasPressed() { return yWasPressed(); }
    public boolean leftBumperWasPressed() { return take(pressed, 4); }
    public boolean rightBumperWasPressed() { return take(pressed, 5); }
    public boolean dpadUpWasPressed() { return take(pressed, 6); }
    public boolean dpadDownWasPressed() { return take(pressed, 7); }
    public boolean dpadLeftWasPressed() { return take(pressed, 8); }
    public boolean dpadRightWasPressed() { return take(pressed, 9); }
    public boolean startWasPressed() { return take(pressed, 10); }
    public boolean optionsWasPressed() { return startWasPressed(); }
    public boolean backWasPressed() { return take(pressed, 11); }
    public boolean shareWasPressed() { return backWasPressed(); }
    public boolean guideWasPressed() { return take(pressed, 12); }
    public boolean psWasPressed() { return guideWasPressed(); }
    public boolean leftStickButtonWasPressed() { return take(pressed, 13); }
    public boolean rightStickButtonWasPressed() { return take(pressed, 14); }
    public boolean aWasReleased() { return take(released, 0); }
    public boolean bWasReleased() { return take(released, 1); }
    public boolean xWasReleased() { return take(released, 2); }
    public boolean yWasReleased() { return take(released, 3); }
    public boolean crossWasReleased() { return aWasReleased(); }
    public boolean circleWasReleased() { return bWasReleased(); }
    public boolean squareWasReleased() { return xWasReleased(); }
    public boolean triangleWasReleased() { return yWasReleased(); }
    public boolean leftBumperWasReleased() { return take(released, 4); }
    public boolean rightBumperWasReleased() { return take(released, 5); }
    public boolean dpadUpWasReleased() { return take(released, 6); }
    public boolean dpadDownWasReleased() { return take(released, 7); }
    public boolean dpadLeftWasReleased() { return take(released, 8); }
    public boolean dpadRightWasReleased() { return take(released, 9); }
    public boolean startWasReleased() { return take(released, 10); }
    public boolean backWasReleased() { return take(released, 11); }
    public boolean guideWasReleased() { return take(released, 12); }
    public boolean leftStickButtonWasReleased() { return take(released, 13); }
    public boolean rightStickButtonWasReleased() { return take(released, 14); }

    public boolean atRest() {
        return Math.abs(left_stick_x) < 0.05 && Math.abs(left_stick_y) < 0.05 && Math.abs(right_stick_x) < 0.05
                && Math.abs(right_stick_y) < 0.05 && left_trigger < 0.05 && right_trigger < 0.05;
    }
    public void rumble(int durationMs) { }
    public void rumble(double rumble1, double rumble2, int durationMs) { }
    public void rumbleBlips(int count) { }
    public void stopRumble() { }
    public boolean isRumbling() { return false; }
    public void setLedColor(double r, double g, double b, int durationMs) { }
    public void copy(Gamepad o) {
        left_stick_x = o.left_stick_x; left_stick_y = o.left_stick_y; right_stick_x = o.right_stick_x;
        right_stick_y = o.right_stick_y; left_trigger = o.left_trigger; right_trigger = o.right_trigger;
        a = o.a; b = o.b; x = o.x; y = o.y; left_bumper = o.left_bumper; right_bumper = o.right_bumper;
        dpad_up = o.dpad_up; dpad_down = o.dpad_down; dpad_left = o.dpad_left; dpad_right = o.dpad_right;
        start = o.start; back = o.back; guide = o.guide; left_stick_button = o.left_stick_button;
        right_stick_button = o.right_stick_button; cross = a; circle = b; square = x; triangle = y;
    }
}
