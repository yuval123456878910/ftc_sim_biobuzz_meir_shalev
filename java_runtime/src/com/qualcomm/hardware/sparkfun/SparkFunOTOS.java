package com.qualcomm.hardware.sparkfun;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import ftcsim.Bridge;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** SparkFun optical odometry: x = right, y = forward, heading + = left. Tracks the simulated robot's center. */
public class SparkFunOTOS implements HardwareDevice {
    public static class Pose2D {
        public double x, y, h;
        public Pose2D() { }
        public Pose2D(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }
        public void set(Pose2D p) { x = p.x; y = p.y; h = p.h; }
        @Override public String toString() { return String.format("(%.3f, %.3f, %.3f)", x, y, h); }
    }
    public static class Version { public byte minor = 0, major = 1; }
    public static class SignalProcessConfig {
        public boolean enLut = true, enAcc = true, enRot = true, enVar = true;
        public SignalProcessConfig() { }
        public SignalProcessConfig(byte v) { }
    }
    public static class Status {
        public boolean warnTiltAngle, warnOpticalTracking, errorPaa, errorLsm;
    }
    private final String name;
    private DistanceUnit dist = DistanceUnit.INCH;
    private AngleUnit ang = AngleUnit.DEGREES;
    private double linear = 1, angular = 1;
    private Pose2D offset = new Pose2D();
    public SparkFunOTOS(String name) { this.name = name; }
    /** x fwd, y left, heading, vx, vy, w (inches, radians) of the simulated odometry. */
    private double[] raw() {
        String[] f = Bridge.dev("odometry", name, "_pose").split(" ");
        double[] v = new double[6];
        for (int i = 0; i < 6; i++) v[i] = Double.parseDouble(f[i]);
        return v;
    }
    public boolean begin() { return true; }
    public boolean isConnected() { return true; }
    public void getVersionInfo(Version hw, Version fw) { }
    public boolean selfTest() { return true; }
    public boolean calibrateImu() { return true; }
    public boolean calibrateImu(int numSamples, boolean waitUntilDone) { return true; }
    public int getImuCalibrationProgress() { return 0; }
    public DistanceUnit getLinearUnit() { return dist; }
    public void setLinearUnit(DistanceUnit u) { dist = u; }
    public AngleUnit getAngularUnit() { return ang; }
    public void setAngularUnit(AngleUnit u) { ang = u; }
    public double getLinearScalar() { return linear; }
    public boolean setLinearScalar(double s) { linear = s; return true; }
    public double getAngularScalar() { return angular; }
    public boolean setAngularScalar(double s) { angular = s; return true; }
    public void resetTracking() { Bridge.dev("odometry", name, "resetPosAndIMU"); }
    public SignalProcessConfig getSignalProcessConfig() { return new SignalProcessConfig(); }
    public void setSignalProcessConfig(SignalProcessConfig c) { }
    public Status getStatus() { return new Status(); }
    public Pose2D getOffset() { return offset; }
    public void setOffset(Pose2D p) { offset = p; }
    public Pose2D getPosition() {
        double[] v = raw();
        return new Pose2D(dist.fromInches(-v[1]), dist.fromInches(v[0]), ang.fromRadians(v[2]));
    }
    public void setPosition(Pose2D p) {
        Bridge.dev("odometry", name, "_setpose", DistanceUnit.INCH.fromUnit(dist, p.y),
                -DistanceUnit.INCH.fromUnit(dist, p.x), AngleUnit.RADIANS.fromUnit(ang, p.h));
    }
    public Pose2D getVelocity() {
        double[] v = raw();
        return new Pose2D(dist.fromInches(-v[4]), dist.fromInches(v[3]),
                ang == AngleUnit.DEGREES ? Math.toDegrees(v[5]) : v[5]);
    }
    public Pose2D getAcceleration() { return new Pose2D(); }
    public Pose2D getPositionStdDev() { return new Pose2D(); }
    public Pose2D getVelocityStdDev() { return new Pose2D(); }
    public Pose2D getAccelerationStdDev() { return new Pose2D(); }
    public void getPosVelAcc(Pose2D pos, Pose2D vel, Pose2D acc) {
        pos.set(getPosition()); vel.set(getVelocity()); acc.set(getAcceleration());
    }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
