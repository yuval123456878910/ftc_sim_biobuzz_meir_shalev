package ftcsim;

import com.qualcomm.robotcore.hardware.ServoImplEx;

public class SimServo extends ServoImplEx {
    final String name;
    private Direction dir = Direction.FORWARD;
    private double pos = 0, sent = Double.NaN;
    public SimServo(String name) { this.name = name; }
    public void setPosition(double p) {
        pos = Math.max(0, Math.min(1, p));
        if (pos == sent) { Bridge.poll(); return; }     // unchanged: no round trip to the simulator
        sent = pos;
        Bridge.dev("servo", name, "setPosition", pos);
    }
    public double getPosition() { return pos; }
    public void setDirection(Direction d) { dir = d; sent = Double.NaN; Bridge.dev("servo", name, "setDirection", d.name()); }
    public Direction getDirection() { return dir; }
    public void setPwmRange(PwmRange r) {
        pwmRange = r; sent = Double.NaN;
        Bridge.dev("servo", name, "setPwmRange", r.usPulseLower, r.usPulseUpper);
    }
    public void scaleRange(double min, double max) { sent = Double.NaN; Bridge.dev("servo", name, "scaleRange", min, max); }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
