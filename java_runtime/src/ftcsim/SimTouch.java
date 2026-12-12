package ftcsim;

import com.qualcomm.robotcore.hardware.TouchSensor;

public class SimTouch implements TouchSensor {
    final String name;
    public SimTouch(String name) { this.name = name; }
    public boolean isPressed() { return Bridge.dev("touch", name, "isPressed").equals("1"); }
    public double getValue() { return isPressed() ? 1 : 0; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
