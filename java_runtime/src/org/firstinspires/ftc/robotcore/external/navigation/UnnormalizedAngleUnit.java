package org.firstinspires.ftc.robotcore.external.navigation;

public enum UnnormalizedAngleUnit {
    DEGREES, RADIANS;
    public double fromDegrees(double d) { return this == DEGREES ? d : Math.toRadians(d); }
    public double fromRadians(double r) { return this == RADIANS ? r : Math.toDegrees(r); }
    public double toDegrees(double mine) { return this == DEGREES ? mine : Math.toDegrees(mine); }
    public double toRadians(double mine) { return this == RADIANS ? mine : Math.toRadians(mine); }
    public double fromUnit(UnnormalizedAngleUnit them, double theirs) { return them == DEGREES ? fromDegrees(theirs) : fromRadians(theirs); }
    public AngleUnit getNormalized() { return this == DEGREES ? AngleUnit.DEGREES : AngleUnit.RADIANS; }
}
