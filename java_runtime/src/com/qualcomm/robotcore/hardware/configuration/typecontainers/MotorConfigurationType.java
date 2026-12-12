package com.qualcomm.robotcore.hardware.configuration.typecontainers;

public class MotorConfigurationType {
    private final double ticksPerRev;
    public MotorConfigurationType(double ticksPerRev) { this.ticksPerRev = ticksPerRev; }
    public double getTicksPerRev() { return ticksPerRev; }
    public double getMaxRPM() { return 312; }
    public double getGearing() { return 19.2; }
    public double getAchieveableMaxRPMFraction() { return 0.85; }
    public double getAchieveableMaxTicksPerSecond() { return getMaxRPM() / 60.0 * ticksPerRev * getAchieveableMaxRPMFraction(); }
    public MotorConfigurationType clone() { return new MotorConfigurationType(ticksPerRev); }
    public void setAchieveableMaxRPMFraction(double f) { }
}
