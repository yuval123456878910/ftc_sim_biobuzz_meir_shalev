package ftcsim;

import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class SimMotor implements DcMotorEx {
    final String name;
    private Direction dir = Direction.FORWARD;
    private RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
    private ZeroPowerBehavior zpb = ZeroPowerBehavior.BRAKE;
    private int target = 0, tolerance = 10;
    private PIDFCoefficients pidf = new PIDFCoefficients(10, 3, 0, 0);
    private boolean enabled = true;

    public SimMotor(String name) { this.name = name; }
    /** Last power sent: the same power again is not sent (code sets every motor every loop; each send is a
     *  round trip to the simulator). Any other setting change sends the next power again. */
    private double lastPower = Double.NaN;
    private String d(String m, Object... a) {
        if (m.startsWith("set") && !m.equals("setPower")) lastPower = Double.NaN;
        return Bridge.dev("motor", name, m, a);
    }

    public void setPower(double p) {
        if (!enabled || p == lastPower) { Bridge.poll(); return; }
        lastPower = p;
        d("setPower", p);
    }
    public double getPower() { return Bridge.num(d("getPower")); }
    public void setDirection(Direction direction) { dir = direction; d("setDirection", direction.name()); }
    public Direction getDirection() { return dir; }
    public void setMode(RunMode m) { mode = m; d("setMode", m.name()); }
    public RunMode getMode() { return mode; }
    public void setZeroPowerBehavior(ZeroPowerBehavior b) { zpb = b; d("setZeroPowerBehavior", b.name()); }
    public ZeroPowerBehavior getZeroPowerBehavior() { return zpb; }
    public void setPowerFloat() { setZeroPowerBehavior(ZeroPowerBehavior.FLOAT); setPower(0); }
    public boolean getPowerFloat() { return zpb == ZeroPowerBehavior.FLOAT; }
    public void setTargetPosition(int position) { target = position; d("setTargetPosition", position); }
    public int getTargetPosition() { return target; }
    public boolean isBusy() { return d("isBusy").equals("1"); }
    public int getCurrentPosition() { return (int) Bridge.num(d("getCurrentPosition")); }
    public MotorConfigurationType getMotorType() {
        return new MotorConfigurationType(Bridge.num(d("getTicksPerRev")));
    }
    public void setMotorType(MotorConfigurationType t) { }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
    // DcMotorEx
    public void setMotorEnable() { enabled = true; }
    public void setMotorDisable() { enabled = false; setPower(0); }
    public boolean isMotorEnabled() { return enabled; }
    public void setVelocity(double ticksPerSecond) { d("setVelocity", ticksPerSecond); }
    public void setVelocity(double v, AngleUnit unit) { d("setVelocity", v, unit.name()); }
    public double getVelocity() { return Bridge.num(d("getVelocity")); }
    public double getVelocity(AngleUnit unit) { return Bridge.num(d("getVelocity", unit.name())); }
    public void setPIDCoefficients(RunMode m, PIDCoefficients c) { }
    public void setPIDFCoefficients(RunMode m, PIDFCoefficients c) {
        if (m == RunMode.RUN_TO_POSITION) { setPositionPIDFCoefficients(c.p); return; }
        setVelocityPIDFCoefficients(c.p, c.i, c.d, c.f);
    }
    public void setVelocityPIDFCoefficients(double p, double i, double dd, double f) {
        pidf = new PIDFCoefficients(p, i, dd, f);
        d("setVelocityPIDFCoefficients", p, i, dd, f);       // the simulated hub uses them
    }
    public void setPositionPIDFCoefficients(double p) { d("setPositionPIDFCoefficients", p); }
    public PIDCoefficients getPIDCoefficients(RunMode m) { return new PIDCoefficients(pidf.p, pidf.i, pidf.d); }
    public PIDFCoefficients getPIDFCoefficients(RunMode m) { return pidf; }
    public void setTargetPositionTolerance(int t) { tolerance = t; d("setTargetPositionTolerance", t); }
    public int getTargetPositionTolerance() { return tolerance; }
    public double getCurrent(CurrentUnit unit) { double a = Bridge.num(d("getCurrent")); return unit == CurrentUnit.MILLIAMPS ? a * 1000 : a; }
    public double getCurrentAlert(CurrentUnit unit) { return 99; }
    public void setCurrentAlert(double c, CurrentUnit unit) { }
    public boolean isOverCurrent() { return false; }
}
