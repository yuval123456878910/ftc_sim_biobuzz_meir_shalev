package ftcsim;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.*;

/** BNO055IMU on top of the simulated IMU. */
public class SimOldIMU extends com.qualcomm.hardware.bosch.BNO055IMUImpl implements HardwareDevice, IntegratingGyroscope {
    private final String name;
    private final SimIMU imu;
    private double zero = 0;                 // radians, where initialize() ran
    private Parameters params = new Parameters();
    public SimOldIMU(String name) { this.name = name; imu = new SimIMU(name); }
    private double raw() { return imu.getRobotYawPitchRollAngles().getYaw(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS); }
    private double yaw() { return org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeRadians(raw() - zero); }
    public boolean initialize(Parameters p) { params = p; zero = raw(); return true; }
    public Parameters getParameters() { return params; }
    private org.firstinspires.ftc.robotcore.external.navigation.AngleUnit unit() { return params.angleUnit.toAngleUnit(); }
    public Orientation getAngularOrientation() { return getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, unit()); }
    public Orientation getAngularOrientation(AxesReference r, AxesOrder o, org.firstinspires.ftc.robotcore.external.navigation.AngleUnit u) {
        float y = (float) u.fromRadians(yaw());          // the hub lies flat: only the Z angle is not 0
        int z = o.name().indexOf('Z');
        return new Orientation(r, o, u, z == 0 ? y : 0f, z == 1 ? y : 0f, z == 2 ? y : 0f, System.nanoTime());
    }
    public AngularVelocity getAngularVelocity() { return imu.getRobotAngularVelocity(unit()); }
    public AngularVelocity getAngularVelocity(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit u) { return imu.getRobotAngularVelocity(u); }
    public Acceleration getGravity() { return new Acceleration(DistanceUnit.METER, 0, 0, 9.81, System.nanoTime()); }
    public Acceleration getOverallAcceleration() { return getGravity(); }
    public Acceleration getAcceleration() { return getGravity(); }
    public Acceleration getLinearAcceleration() { return new Acceleration(); }
    public Quaternion getQuaternionOrientation() {
        double y = yaw();
        return new Quaternion((float) Math.cos(y / 2), 0f, 0f, (float) Math.sin(y / 2), System.nanoTime());
    }
    public Position getPosition() { return new Position(); }
    public Velocity getVelocity() { return new Velocity(); }
    public void startAccelerationIntegration(Position p, Velocity v, int ms) { }
    public void stopAccelerationIntegration() { }
    public SystemStatus getSystemStatus() { return SystemStatus.RUNNING_FUSION; }
    public SystemError getSystemError() { return SystemError.NO_ERROR; }
    public CalibrationStatus getCalibrationStatus() { return new CalibrationStatus(); }
    public CalibrationData readCalibrationData() { return new CalibrationData(); }
    public boolean isGyroCalibrated() { return true; }
    public boolean isAccelerometerCalibrated() { return true; }
    public boolean isMagnetometerCalibrated() { return true; }
    public boolean isSystemCalibrated() { return true; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
