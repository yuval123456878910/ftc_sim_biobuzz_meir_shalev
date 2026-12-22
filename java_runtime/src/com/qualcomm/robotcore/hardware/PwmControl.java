package com.qualcomm.robotcore.hardware;

/** Servo pulse width control (REV hub servo ports). */
public interface PwmControl {
    class PwmRange {
        public static final double usFrameDefault = 20000;
        public static final double usPulseLowerDefault = 600;
        public static final double usPulseUpperDefault = 2400;
        public static final PwmRange defaultRange = new PwmRange(usPulseLowerDefault, usPulseUpperDefault);

        public final double usPulseLower, usPulseUpper, usFrame;

        public PwmRange(double usPulseLower, double usPulseUpper) { this(usPulseLower, usPulseUpper, usFrameDefault); }
        public PwmRange(double usPulseLower, double usPulseUpper, double usFrame) {
            this.usPulseLower = usPulseLower; this.usPulseUpper = usPulseUpper; this.usFrame = usFrame;
        }
        @Override public boolean equals(Object o) {
            if (!(o instanceof PwmRange)) return false;
            PwmRange r = (PwmRange) o;
            return r.usPulseLower == usPulseLower && r.usPulseUpper == usPulseUpper && r.usFrame == usFrame;
        }
        @Override public int hashCode() { return Double.hashCode(usPulseLower) * 31 + Double.hashCode(usPulseUpper); }
    }

    void setPwmRange(PwmRange range);
    PwmRange getPwmRange();
    void setPwmEnable();
    void setPwmDisable();
    boolean isPwmEnabled();
}
