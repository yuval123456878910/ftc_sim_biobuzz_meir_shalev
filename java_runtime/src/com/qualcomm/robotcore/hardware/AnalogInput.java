package com.qualcomm.robotcore.hardware;

/** Analog port (potentiometer, absolute encoder...). Not simulated: always 0 V. */
public class AnalogInput implements HardwareDevice {
    private final String name;
    public AnalogInput(String name) { this.name = name; }
    public double getVoltage() { return 0; }
    public double getMaxVoltage() { return 3.3; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
