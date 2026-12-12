package org.firstinspires.ftc.robotcore.external.navigation;

public enum DistanceUnit {
    METER(0), CM(1), MM(2), INCH(3);

    public static final double infinity = Double.MAX_VALUE;
    public static final double mmPerInch = 25.4;
    public static final double mPerInch = 0.0254;
    public final byte bVal;
    DistanceUnit(int i) { bVal = (byte) i; }

    private double perInch() {
        switch (this) { case METER: return 0.0254; case CM: return 2.54; case MM: return 25.4; default: return 1; }
    }
    public double fromInches(double inches) { return inches == infinity ? infinity : inches * perInch(); }
    public double toInches(double v) { return v == infinity ? infinity : v / perInch(); }
    public double fromMeters(double m) { return fromInches(METER.toInches(m)); }
    public double fromCm(double cm) { return fromInches(CM.toInches(cm)); }
    public double fromMm(double mm) { return fromInches(MM.toInches(mm)); }
    public double toMeters(double v) { return METER.fromInches(toInches(v)); }
    public double toCm(double v) { return CM.fromInches(toInches(v)); }
    public double toMm(double v) { return MM.fromInches(toInches(v)); }
    public double fromUnit(DistanceUnit him, double his) { return fromInches(him.toInches(his)); }
    public double toUnit(DistanceUnit him, double mine) { return him.fromInches(toInches(mine)); }
    @Override public String toString() {
        switch (this) { case METER: return "m"; case CM: return "cm"; case MM: return "mm"; default: return "in"; }
    }
}
