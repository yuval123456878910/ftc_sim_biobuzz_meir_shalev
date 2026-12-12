package com.qualcomm.hardware.gobilda;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import ftcsim.Bridge;
import org.firstinspires.ftc.robotcore.external.navigation.*;

/** goBILDA Pinpoint odometry computer. Positions are relative to the last reset / setPosition. */
public class GoBildaPinpointDriver implements HardwareDevice {
    public enum EncoderDirection { FORWARD, REVERSED }
    public enum GoBildaOdometryPods { goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD }
    public enum DeviceStatus { NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED, FAULT_IMU_RUNAWAY, FAULT_BAD_READ }
    public enum ReadData { ONLY_UPDATE_HEADING }

    private final String name;
    private double x, y, h, vx, vy, w;     // inches, radians

    public GoBildaPinpointDriver(String name) { this.name = name; update(); }

    public void update() {
        String[] f = Bridge.dev("odometry", name, "_pose").split(" ");
        x = Double.parseDouble(f[0]); y = Double.parseDouble(f[1]); h = Double.parseDouble(f[2]);
        vx = Double.parseDouble(f[3]); vy = Double.parseDouble(f[4]); w = Double.parseDouble(f[5]);
    }
    public void update(ReadData data) { update(); }
    public void setOffsets(double xOffset, double yOffset) { }
    public void setOffsets(double xOffset, double yOffset, DistanceUnit unit) { }
    public void setEncoderResolution(GoBildaOdometryPods pods) { }
    public void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) { }
    public void setEncoderResolution(double ticksPerMm) { }
    public void setEncoderDirections(EncoderDirection xEncoder, EncoderDirection yEncoder) { }
    public void setYawScalar(double s) { }
    public void resetPosAndIMU() { Bridge.dev("odometry", name, "resetPosAndIMU"); update(); }
    public void recalibrateIMU() { }
    public void setPosition(Pose2D pos) {
        Bridge.dev("odometry", name, "_setpose", pos.getX(DistanceUnit.INCH), pos.getY(DistanceUnit.INCH), pos.getHeading(AngleUnit.RADIANS));
        update();
    }
    public void setPosX(double posX, DistanceUnit unit) { setPosition(new Pose2D(DistanceUnit.INCH, DistanceUnit.INCH.fromUnit(unit, posX), y, AngleUnit.RADIANS, h)); }
    public void setPosY(double posY, DistanceUnit unit) { setPosition(new Pose2D(DistanceUnit.INCH, x, DistanceUnit.INCH.fromUnit(unit, posY), AngleUnit.RADIANS, h)); }
    public void setHeading(double heading, AngleUnit unit) { setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, AngleUnit.RADIANS.fromUnit(unit, heading))); }
    public Pose2D getPosition() { return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h); }
    public double getPosX(DistanceUnit unit) { return unit.fromInches(x); }
    public double getPosY(DistanceUnit unit) { return unit.fromInches(y); }
    public double getPosX() { return DistanceUnit.MM.fromInches(x); }
    public double getPosY() { return DistanceUnit.MM.fromInches(y); }
    public double getHeading(AngleUnit unit) { return unit.fromRadians(h); }
    public double getHeading(UnnormalizedAngleUnit unit) { return unit.fromRadians(h); }
    public double getHeading() { return h; }
    public double getVelX(DistanceUnit unit) { return unit.fromInches(vx); }
    public double getVelY(DistanceUnit unit) { return unit.fromInches(vy); }
    public double getVelX() { return DistanceUnit.MM.fromInches(vx); }
    public double getVelY() { return DistanceUnit.MM.fromInches(vy); }
    public double getHeadingVelocity(UnnormalizedAngleUnit unit) { return unit.fromRadians(w); }
    public double getHeadingVelocity() { return w; }
    public DeviceStatus getDeviceStatus() { return DeviceStatus.READY; }
    public int getLoopTime() { return 652; }
    public double getFrequency() { return 1500; }
    public int getEncoderX() { return (int) (x * 505.3); }
    public int getEncoderY() { return (int) (y * 505.3); }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
