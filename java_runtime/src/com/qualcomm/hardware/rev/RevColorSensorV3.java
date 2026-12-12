package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.*;
import ftcsim.Bridge;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class RevColorSensorV3 implements ColorSensor, NormalizedColorSensor, DistanceSensor {
    private final String name;
    private float gain = 1;
    public RevColorSensorV3(String name) { this.name = name; }
    /** r g b (0..1) and distance in inches */
    private double[] sample() {
        String[] f = Bridge.dev("color", name, "_color").split(" ");
        return new double[]{Double.parseDouble(f[0]), Double.parseDouble(f[1]), Double.parseDouble(f[2]), Double.parseDouble(f[3])};
    }
    public int red() { return (int) (sample()[0] * 1000 * gain); }
    public int green() { return (int) (sample()[1] * 1000 * gain); }
    public int blue() { return (int) (sample()[2] * 1000 * gain); }
    public int alpha() { double[] s = sample(); return (int) ((s[0] + s[1] + s[2]) / 3 * 1000 * gain); }
    public int argb() { return getNormalizedColors().toColor(); }
    public void enableLed(boolean enable) { }
    public NormalizedRGBA getNormalizedColors() {
        double[] s = sample();
        return new NormalizedRGBA((float) Math.min(1, s[0] * gain), (float) Math.min(1, s[1] * gain),
                (float) Math.min(1, s[2] * gain), (float) Math.min(1, (s[0] + s[1] + s[2]) / 3 * gain));
    }
    public float getGain() { return gain; }
    public void setGain(float g) { gain = g; }
    public double getDistance(DistanceUnit unit) { return unit.fromInches(sample()[3]); }
    public double getLightDetected() { double[] s = sample(); return (s[0] + s[1] + s[2]) / 3; }
    public Manufacturer getManufacturer() { return Manufacturer.Broadcom; }
    public String getDeviceName() { return name; }
    public String getConnectionInfo() { return "sim"; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
