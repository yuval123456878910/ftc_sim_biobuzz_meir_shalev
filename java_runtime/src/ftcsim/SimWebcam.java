package ftcsim;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

public class SimWebcam implements WebcamName {
    final String name;
    public SimWebcam(String name) { this.name = name; }
    public String getDeviceName() { return name; }
    public boolean isWebcam() { return true; }
    public boolean isAttached() { return true; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
