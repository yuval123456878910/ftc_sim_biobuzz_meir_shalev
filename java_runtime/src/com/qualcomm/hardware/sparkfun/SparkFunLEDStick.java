package com.qualcomm.hardware.sparkfun;

import com.qualcomm.robotcore.hardware.HardwareDevice;

/** LED stick: accepted, draws no light. */
public class SparkFunLEDStick implements HardwareDevice {
    private final String name;
    public SparkFunLEDStick(String name) { this.name = name; }
    public void setColor(int position, int color) { }
    public void setColor(int color) { }
    public void setColors(int[] colors) { }
    public void setBrightness(int position, int brightness) { }
    public void setBrightness(int brightness) { }
    public void turnAllOff() { }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
