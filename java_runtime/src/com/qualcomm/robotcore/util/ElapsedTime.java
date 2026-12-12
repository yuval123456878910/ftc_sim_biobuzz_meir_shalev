package com.qualcomm.robotcore.util;

import ftcsim.Bridge;
import ftcsim.SimClock;

import java.util.concurrent.TimeUnit;

/** Measures SIMULATION time, so it stays right when the simulator is paused or sped up. */
public class ElapsedTime {
    public enum Resolution { SECONDS, MILLISECONDS }
    public static final long SECOND_IN_NANO = 1000000000L;
    public static final long MILLIS_IN_NANO = 1000000L;

    private long start;
    private final double resolution;

    public ElapsedTime() { this(Resolution.SECONDS); }
    public ElapsedTime(long startTime) { start = startTime; resolution = SECOND_IN_NANO; }
    public ElapsedTime(Resolution r) { reset(); resolution = r == Resolution.SECONDS ? SECOND_IN_NANO : MILLIS_IN_NANO; }

    protected long nsNow() { Bridge.poll(); return SimClock.nanos(); }
    public long now(TimeUnit unit) { return unit.convert(nsNow(), TimeUnit.NANOSECONDS); }
    public void reset() { start = nsNow(); }
    public double startTime() { return start / resolution; }
    public long startTimeNanoseconds() { return start; }
    public double time() { return (nsNow() - start) / resolution; }
    public long time(TimeUnit unit) { return unit.convert(nanoseconds(), TimeUnit.NANOSECONDS); }
    public double seconds() { return nanoseconds() / (double) SECOND_IN_NANO; }
    public double milliseconds() { return seconds() * 1000; }
    public long nanoseconds() { return nsNow() - start; }
    public Resolution getResolution() { return resolution == SECOND_IN_NANO ? Resolution.SECONDS : Resolution.MILLISECONDS; }
    public void log(String label) { RobotLog.v(label + ": " + this); }
    @Override public String toString() { return String.format("%.4f seconds", seconds()); }
}
