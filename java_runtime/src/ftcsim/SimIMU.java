package ftcsim;

import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.*;

public class SimIMU implements IMU {
    final String name;
    public SimIMU(String name) { this.name = name; }
    public boolean initialize(Parameters p) { return true; }
    public void resetYaw() { Bridge.dev("imu", name, "resetYaw"); }
    public YawPitchRollAngles getRobotYawPitchRollAngles() {
        double yaw = Bridge.num(Bridge.dev("imu", name, "_ypr"));
        return new YawPitchRollAngles(AngleUnit.DEGREES, Math.toDegrees(yaw), 0, 0, System.nanoTime());
    }
    public Orientation getRobotOrientation(AxesReference r, AxesOrder o, AngleUnit u) {
        double yaw = Bridge.num(Bridge.dev("imu", name, "_ypr"));
        return new Orientation(r, o, u, (float) u.fromRadians(yaw), 0f, 0f, System.nanoTime());
    }
    public Quaternion getRobotOrientationAsQuaternion() {
        double yaw = Bridge.num(Bridge.dev("imu", name, "_ypr"));
        // The simulated hub lies flat. The tiny tilt is there because a real IMU never reads exactly 0:
        // code may take x = y = z = 0 for "no measurement yet".
        return new Quaternion((float) Math.cos(yaw / 2), 1e-5f, 0f, (float) Math.sin(yaw / 2), System.nanoTime());
    }
    public AngularVelocity getRobotAngularVelocity(AngleUnit unit) {
        double z = Bridge.num(Bridge.dev("imu", name, "_angvel"));
        return new AngularVelocity(unit, 0f, 0f, (float) unit.fromRadians(z), System.nanoTime());
    }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
