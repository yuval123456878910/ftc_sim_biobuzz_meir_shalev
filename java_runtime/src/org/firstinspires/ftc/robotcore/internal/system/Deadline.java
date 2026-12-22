package org.firstinspires.ftc.robotcore.internal.system;

import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.concurrent.TimeUnit;

public class Deadline extends ElapsedTime {
    private final double seconds;
    private boolean expired = false;
    public Deadline(long duration, TimeUnit unit) { seconds = unit.toNanos(duration) / 1e9; }
    @Override public void reset() { super.reset(); expired = false; }
    public void expire() { expired = true; }
    public boolean hasExpired() { return expired || seconds() >= seconds; }
    public long timeRemaining(TimeUnit u) { return u.convert((long) (Math.max(0, seconds - seconds()) * 1e9), TimeUnit.NANOSECONDS); }
}
