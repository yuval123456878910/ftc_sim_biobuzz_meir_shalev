package com.qualcomm.robotcore.hardware;

/** A servo with pulse width control. Every simulated servo is one (ftcsim.SimServo). */
public abstract class ServoImplEx implements Servo, PwmControl {
    protected PwmRange pwmRange = PwmRange.defaultRange;
    protected boolean pwmEnabled = true;

    public PwmRange getPwmRange() { return pwmRange; }
    public void setPwmEnable() { pwmEnabled = true; }
    public void setPwmDisable() { pwmEnabled = false; }
    public boolean isPwmEnabled() { return pwmEnabled; }
}
