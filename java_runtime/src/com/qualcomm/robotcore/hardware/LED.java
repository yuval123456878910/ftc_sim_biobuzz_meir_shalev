package com.qualcomm.robotcore.hardware;

/** A digital LED. The simulator remembers on / off but draws no light. */
public class LED implements HardwareDevice {
    private final String name;
    private boolean on = false;
    public LED(String name) { this.name = name; }
    public void enable(boolean enableLed) { on = enableLed; }
    public void enableLight(boolean enable) { on = enable; }
    public void on() { on = true; }
    public void off() { on = false; }
    public boolean isLightOn() { return on; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
