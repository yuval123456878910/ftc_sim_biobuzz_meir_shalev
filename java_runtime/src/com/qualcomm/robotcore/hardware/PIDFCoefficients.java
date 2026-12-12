package com.qualcomm.robotcore.hardware;

public class PIDFCoefficients {
    public double p, i, d, f;
    public MotorControlAlgorithm algorithm = MotorControlAlgorithm.PIDF;
    public PIDFCoefficients() { }
    public PIDFCoefficients(double p, double i, double d, double f) { this.p = p; this.i = i; this.d = d; this.f = f; }
    public PIDFCoefficients(double p, double i, double d, double f, MotorControlAlgorithm a) { this(p, i, d, f); algorithm = a; }
    public PIDFCoefficients(PIDFCoefficients o) { this(o.p, o.i, o.d, o.f, o.algorithm); }
}
