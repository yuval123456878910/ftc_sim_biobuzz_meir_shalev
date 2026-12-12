package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import ftcsim.SimTouch;

/** Also works as a DigitalChannel (getState() is true when NOT pressed, like the real REV sensor). */
public class RevTouchSensor extends SimTouch implements DigitalChannel {
    private Mode mode = Mode.INPUT;
    public RevTouchSensor(String name) { super(name); }
    public Mode getMode() { return mode; }
    public void setMode(Mode m) { mode = m; }
    public boolean getState() { return !isPressed(); }
    public void setState(boolean s) { }
}
