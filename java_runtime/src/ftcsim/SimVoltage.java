package ftcsim;

import com.qualcomm.robotcore.hardware.VoltageSensor;

public class SimVoltage implements VoltageSensor {
    /** The robot's battery voltage: it sags while motors pull current. */
    public double getVoltage() { return Bridge.num(Bridge.call("V")); }
    public String getDeviceName() { return "Control Hub"; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
