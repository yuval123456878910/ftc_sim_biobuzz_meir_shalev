package org.firstinspires.ftc.robotcore.external.navigation;

public class Velocity {
    public DistanceUnit unit;
    public double xVeloc, yVeloc, zVeloc;
    public long acquisitionTime;
    public Velocity() { this(DistanceUnit.MM, 0, 0, 0, 0); }
    public Velocity(DistanceUnit unit, double x, double y, double z, long acquisitionTime) {
        this.unit = unit; xVeloc = x; yVeloc = y; zVeloc = z; this.acquisitionTime = acquisitionTime;
    }
    public Velocity toUnit(DistanceUnit u) {
        return new Velocity(u, u.fromUnit(unit, xVeloc), u.fromUnit(unit, yVeloc), u.fromUnit(unit, zVeloc), acquisitionTime);
    }
    @Override public String toString() { return String.format("(%.3f %.3f %.3f)%s/s", xVeloc, yVeloc, zVeloc, unit); }
}
