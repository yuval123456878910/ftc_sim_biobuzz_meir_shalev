package com.qualcomm.hardware.bosch;

import org.firstinspires.ftc.robotcore.external.navigation.Acceleration;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.Velocity;

/** The older IMU class many teams still use. Heading is 0 where initialize() ran, + = turned left. */
public interface BNO055IMU {
    enum AngleUnit { DEGREES, RADIANS;
        public org.firstinspires.ftc.robotcore.external.navigation.AngleUnit toAngleUnit() {
            return this == DEGREES ? org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES
                    : org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS; }
    }
    enum AccelUnit { METERS_PERSEC_PERSEC, MILLI_EARTH_GRAVITY }
    enum TempUnit { CELSIUS, FARENHEIT }
    enum SensorMode { CONFIG, ACCONLY, MAGONLY, GYRONLY, ACCMAG, ACCGYRO, MAGGYRO, AMG, IMU, COMPASS, M4G, NDOF_FMC_OFF, NDOF, DISABLED }
    enum SystemStatus { RUNNING_FUSION; public String toShortString() { return "fusion"; } }
    enum SystemError { NO_ERROR }
    class CalibrationStatus {
        @Override public String toString() { return "s3 g3 a3 m3"; }
    }
    class CalibrationData {
        public String serialize() { return "{}"; }
        public static CalibrationData deserialize(String s) { return new CalibrationData(); }
    }
    interface AccelerationIntegrator { }
    class Parameters {
        public AngleUnit angleUnit = AngleUnit.RADIANS;
        public AccelUnit accelUnit = AccelUnit.METERS_PERSEC_PERSEC;
        public TempUnit temperatureUnit = TempUnit.CELSIUS;
        public SensorMode mode = SensorMode.IMU;
        public CalibrationData calibrationData = null;
        public String calibrationDataFile = null;
        public AccelerationIntegrator accelerationIntegrationAlgorithm = null;
        public boolean loggingEnabled = false, useExternalCrystal = true;
        public String loggingTag = "AdaFruitIMU";
    }
    boolean initialize(Parameters parameters);
    Parameters getParameters();
    void close();
    Orientation getAngularOrientation();
    Orientation getAngularOrientation(AxesReference reference, AxesOrder order, org.firstinspires.ftc.robotcore.external.navigation.AngleUnit unit);
    AngularVelocity getAngularVelocity();
    Acceleration getGravity();
    Acceleration getOverallAcceleration();
    Acceleration getAcceleration();
    Acceleration getLinearAcceleration();
    Quaternion getQuaternionOrientation();
    Position getPosition();
    Velocity getVelocity();
    void startAccelerationIntegration(Position initialPosition, Velocity initialVelocity, int msPollInterval);
    void stopAccelerationIntegration();
    SystemStatus getSystemStatus();
    SystemError getSystemError();
    CalibrationStatus getCalibrationStatus();
    CalibrationData readCalibrationData();
    boolean isGyroCalibrated();
    boolean isAccelerometerCalibrated();
    boolean isMagnetometerCalibrated();
    boolean isSystemCalibrated();
}
