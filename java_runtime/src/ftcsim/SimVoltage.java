package ftcsim;

import com.qualcomm.robotcore.hardware.VoltageSensor;

public class SimVoltage implements VoltageSensor {
    public double getVoltage() { return 12.8; }
    public String getDeviceName() { return "Control Hub"; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
