package ftcsim;

import com.qualcomm.robotcore.hardware.CRServo;

public class SimCRServo implements CRServo {
    final String name;
    private Direction dir = Direction.FORWARD;
    private double power = 0, sent = Double.NaN;
    public SimCRServo(String name) { this.name = name; }
    public void setPower(double p) {
        power = p;
        if (p == sent) { Bridge.poll(); return; }       // unchanged: no round trip to the simulator
        sent = p;
        Bridge.dev("crservo", name, "setPower", p);
    }
    public double getPower() { return power; }
    public void setDirection(Direction d) { dir = d; sent = Double.NaN; Bridge.dev("crservo", name, "setDirection", d.name()); }
    public Direction getDirection() { return dir; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
