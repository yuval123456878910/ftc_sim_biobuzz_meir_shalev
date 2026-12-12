package org.firstinspires.ftc.robotcore.external.navigation;

public class AngularVelocity {
    public AngleUnit unit;
    public float xRotationRate, yRotationRate, zRotationRate;
    public long acquisitionTime;
    public AngularVelocity() { this(AngleUnit.DEGREES, 0, 0, 0, 0); }
    public AngularVelocity(AngleUnit unit, float x, float y, float z, long t) {
        this.unit = unit; xRotationRate = x; yRotationRate = y; zRotationRate = z; acquisitionTime = t;
    }
}
