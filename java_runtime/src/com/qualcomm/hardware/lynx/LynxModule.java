package com.qualcomm.hardware.lynx;

import com.qualcomm.robotcore.hardware.HardwareDevice;

public class LynxModule implements HardwareDevice {
    public enum BulkCachingMode { OFF, AUTO, MANUAL }
    private BulkCachingMode mode = BulkCachingMode.OFF;
    public void setBulkCachingMode(BulkCachingMode m) { mode = m; }
    public BulkCachingMode getBulkCachingMode() { return mode; }
    public void clearBulkCache() { }
    public void setConstant(int color) { }
    public boolean isParent() { return true; }
    public int getModuleAddress() { return 173; }
    public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    public String getDeviceName() { return "Control Hub"; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
