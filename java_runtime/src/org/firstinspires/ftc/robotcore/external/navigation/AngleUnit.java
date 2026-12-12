package org.firstinspires.ftc.robotcore.external.navigation;

public enum AngleUnit {
    DEGREES(0), RADIANS(1);
    public final byte bVal;
    AngleUnit(int i) { bVal = (byte) i; }

    public double fromDegrees(double d) { return this == DEGREES ? normalizeDegrees(d) : normalizeRadians(Math.toRadians(d)); }
    public float fromDegrees(float d) { return (float) fromDegrees((double) d); }
    public double fromRadians(double r) { return this == RADIANS ? normalizeRadians(r) : normalizeDegrees(Math.toDegrees(r)); }
    public float fromRadians(float r) { return (float) fromRadians((double) r); }
    public double fromUnit(AngleUnit them, double theirs) { return them == DEGREES ? fromDegrees(theirs) : fromRadians(theirs); }
    public float fromUnit(AngleUnit them, float theirs) { return (float) fromUnit(them, (double) theirs); }
    public double toDegrees(double mine) { return this == DEGREES ? normalizeDegrees(mine) : normalizeDegrees(Math.toDegrees(mine)); }
    public float toDegrees(float mine) { return (float) toDegrees((double) mine); }
    public double toRadians(double mine) { return this == RADIANS ? normalizeRadians(mine) : normalizeRadians(Math.toRadians(mine)); }
    public float toRadians(float mine) { return (float) toRadians((double) mine); }
    public double normalize(double mine) { return this == DEGREES ? normalizeDegrees(mine) : normalizeRadians(mine); }
    public float normalize(float mine) { return (float) normalize((double) mine); }
    public static double normalizeDegrees(double d) { while (d >= 180) d -= 360; while (d < -180) d += 360; return d; }
    public static float normalizeDegrees(float d) { return (float) normalizeDegrees((double) d); }
    public static double normalizeRadians(double r) { while (r >= Math.PI) r -= 2 * Math.PI; while (r < -Math.PI) r += 2 * Math.PI; return r; }
    public static float normalizeRadians(float r) { return (float) normalizeRadians((double) r); }
    public UnnormalizedAngleUnit getUnnormalized() { return this == DEGREES ? UnnormalizedAngleUnit.DEGREES : UnnormalizedAngleUnit.RADIANS; }
}
