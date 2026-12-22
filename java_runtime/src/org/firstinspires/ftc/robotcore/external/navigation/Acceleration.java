package org.firstinspires.ftc.robotcore.external.navigation;

public class Acceleration {
    public DistanceUnit unit;
    public double xAccel, yAccel, zAccel;
    public long acquisitionTime;
    public Acceleration() { this(DistanceUnit.MM, 0, 0, 0, 0); }
    public Acceleration(DistanceUnit unit, double x, double y, double z, long acquisitionTime) {
        this.unit = unit; xAccel = x; yAccel = y; zAccel = z; this.acquisitionTime = acquisitionTime;
    }
    public Acceleration toUnit(DistanceUnit u) {
        return new Acceleration(u, u.fromUnit(unit, xAccel), u.fromUnit(unit, yAccel), u.fromUnit(unit, zAccel), acquisitionTime);
    }
    @Override public String toString() { return String.format("(%.3f %.3f %.3f)%s/s^2", xAccel, yAccel, zAccel, unit); }
}
