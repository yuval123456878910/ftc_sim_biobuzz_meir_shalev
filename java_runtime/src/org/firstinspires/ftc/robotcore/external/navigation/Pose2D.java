package org.firstinspires.ftc.robotcore.external.navigation;

public class Pose2D {
    protected final double x, y, heading;
    protected final DistanceUnit distanceUnit;
    protected final AngleUnit headingUnit;
    public Pose2D(DistanceUnit distanceUnit, double x, double y, AngleUnit headingUnit, double heading) {
        this.distanceUnit = distanceUnit; this.x = x; this.y = y; this.headingUnit = headingUnit; this.heading = heading;
    }
    public double getX(DistanceUnit u) { return u.fromUnit(distanceUnit, x); }
    public double getY(DistanceUnit u) { return u.fromUnit(distanceUnit, y); }
    public double getHeading(AngleUnit u) { return u.fromUnit(headingUnit, heading); }
    @Override public String toString() {
        return String.format("Pose2D(x=%.2f in, y=%.2f in, h=%.1f deg)", getX(DistanceUnit.INCH), getY(DistanceUnit.INCH), getHeading(AngleUnit.DEGREES));
    }
}
