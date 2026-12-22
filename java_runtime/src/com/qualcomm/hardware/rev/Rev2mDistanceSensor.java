package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import ftcsim.Bridge;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Rev2mDistanceSensor implements DistanceSensor {
    private final String name;
    public Rev2mDistanceSensor(String name) { this.name = name; }
    public double getDistance(DistanceUnit unit) {
        return unit.fromInches(Bridge.num(Bridge.dev("distance", name, "getDistance", "INCH")));
    }
    public boolean didTimeoutOccur() { return false; }
    public byte getModelID() { return (byte) 0xEE; }          // the VL53L0X's own id
    public Manufacturer getManufacturer() { return Manufacturer.STMicroelectronics; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
