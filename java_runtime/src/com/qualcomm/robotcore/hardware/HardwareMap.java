package com.qualcomm.robotcore.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevTouchSensor;
import ftcsim.*;

import java.util.*;

/** Devices come from the robot configuration in the simulator's Robot Editor. */
public class HardwareMap implements Iterable<HardwareDevice> {
    public class DeviceMapping<T> implements Iterable<T> {
        private final Class<T> type;
        DeviceMapping(Class<T> type) { this.type = type; }
        public T get(String name) { return HardwareMap.this.get(type, name); }
        public Iterator<T> iterator() { return getAll(type).iterator(); }
        public Set<Map.Entry<String, T>> entrySet() {
            Map<String, T> m = new LinkedHashMap<>();
            for (String n : names().keySet()) { T t = tryGet(type, n); if (t != null) m.put(n, t); }
            return m.entrySet();
        }
        public int size() { return getAll(type).size(); }
    }

    public final DeviceMapping<DcMotor> dcMotor = new DeviceMapping<>(DcMotor.class);
    public final DeviceMapping<Servo> servo = new DeviceMapping<>(Servo.class);
    public final DeviceMapping<CRServo> crservo = new DeviceMapping<>(CRServo.class);
    public final DeviceMapping<TouchSensor> touchSensor = new DeviceMapping<>(TouchSensor.class);
    public final DeviceMapping<ColorSensor> colorSensor = new DeviceMapping<>(ColorSensor.class);
    public final DeviceMapping<DistanceSensor> distanceSensor = new DeviceMapping<>(DistanceSensor.class);
    public final DeviceMapping<DigitalChannel> digitalChannel = new DeviceMapping<>(DigitalChannel.class);
    public final DeviceMapping<AnalogInput> analogInput = new DeviceMapping<>(AnalogInput.class);
    public final DeviceMapping<LED> led = new DeviceMapping<>(LED.class);
    public final DeviceMapping<VoltageSensor> voltageSensor = new DeviceMapping<>(VoltageSensor.class);
    /** The Robot Controller app (an Activity, as on the phone). The simulator's has no screen to draw on. */
    public final android.content.Context appContext = new android.app.Activity();

    private final Map<String, HardwareDevice> cache = new HashMap<>();
    private Map<String, String> names;
    private final LynxModule hub = new LynxModule();
    private final SimVoltage voltage = new SimVoltage();

    private Map<String, String> names() {
        if (names == null) {
            names = new LinkedHashMap<>();
            String r = Bridge.call("N");
            if (!r.isEmpty()) for (String e : r.split("\u001e")) { String[] kv = e.split("\u001d"); names.put(kv[0], kv[1]); }
        }
        return names;
    }

    private HardwareDevice create(String kind, String name, Class<?> want) {
        switch (kind) {
            case "motor": Bridge.call("H", "motor", name); return new SimMotor(name);
            case "servo":
            case "crservo":
                if (CRServo.class.isAssignableFrom(want) || DcMotorSimple.class == want) {
                    Bridge.call("H", "crservo", name); return new SimCRServo(name);
                }
                if (kind.equals("crservo")) throw new IllegalArgumentException("'" + name + "' is a continuous servo: use CRServo.class");
                Bridge.call("H", "servo", name); return new SimServo(name);
            case "distance": Bridge.call("H", "distance", name);
                return new com.qualcomm.hardware.andymark.AndyMarkTOF(name);     // also a Rev2mDistanceSensor
            case "color": Bridge.call("H", "color", name); return new RevColorSensorV3(name);
            case "touch": Bridge.call("H", "touch", name); return new RevTouchSensor(name);
            case "imu": Bridge.call("H", "imu", name);
                return want == IMU.class || !want.isAssignableFrom(SimOldIMU.class) || want.isAssignableFrom(SimIMU.class)
                        ? new SimIMU(name) : new SimOldIMU(name);                // BNO055IMU and gyro interfaces
            case "camera":
                Bridge.call("H", "camera", name);
                if (want == com.qualcomm.hardware.limelightvision.Limelight3A.class)
                    return new com.qualcomm.hardware.limelightvision.Limelight3A(name);
                return new SimWebcam(name);
            case "odometry": Bridge.call("H", "odometry", name);
                return want == com.qualcomm.hardware.sparkfun.SparkFunOTOS.class
                        ? new com.qualcomm.hardware.sparkfun.SparkFunOTOS(name) : new GoBildaPinpointDriver(name);
            default: throw new IllegalArgumentException("unknown device kind " + kind);
        }
    }

    /** Lights and analog ports: nothing on the simulated robot, so any name works and they do nothing. */
    private static HardwareDevice accessory(Class<?> c, String name) {
        if (c == LED.class) return new LED(name);
        if (c == AnalogInput.class) return new AnalogInput(name);
        if (c == com.qualcomm.hardware.rev.RevBlinkinLedDriver.class) return new com.qualcomm.hardware.rev.RevBlinkinLedDriver(name);
        if (c == com.qualcomm.hardware.sparkfun.SparkFunLEDStick.class) return new com.qualcomm.hardware.sparkfun.SparkFunLEDStick(name);
        return null;
    }

    public <T> T get(Class<? extends T> classOrInterface, String deviceName) {
        T t = tryGet(classOrInterface, deviceName);
        if (t == null) {
            String kind = names().get(deviceName);
            if (kind == null)
                throw new IllegalArgumentException("Unable to find a hardware device with name \"" + deviceName
                        + "\". Configured devices: " + String.join(", ", new TreeSet<>(names().keySet())));
            throw new IllegalArgumentException("Unable to find a hardware device with name \"" + deviceName
                    + "\" and type " + classOrInterface.getSimpleName() + " (it is a " + kind + ")");
        }
        return t;
    }

    @SuppressWarnings("unchecked")
    public <T> T tryGet(Class<? extends T> classOrInterface, String deviceName) {
        if (classOrInterface == LynxModule.class) return (T) hub;
        if (classOrInterface == VoltageSensor.class) return (T) voltage;
        HardwareDevice extra = accessory(classOrInterface, deviceName);
        if (extra != null) return (T) cache.computeIfAbsent(deviceName + "|" + classOrInterface.getSimpleName(), k -> extra);
        String kind = names().get(deviceName);
        if (kind == null) return null;
        boolean own = kind.equals("imu") || kind.equals("odometry");      // one object per class asked for
        String key = deviceName + "|" + kind + "|" + (CRServo.class.isAssignableFrom(classOrInterface) ? "cr"
                : classOrInterface == com.qualcomm.hardware.limelightvision.Limelight3A.class ? "ll"
                : own ? classOrInterface.getSimpleName() : "");
        HardwareDevice d = cache.get(key);
        if (d == null) {
            try {
                d = create(kind, deviceName, classOrInterface);
            } catch (IllegalArgumentException e) {
                return null;
            }
            cache.put(key, d);
        }
        return classOrInterface.isInstance(d) ? (T) d : null;
    }

    public HardwareDevice get(String deviceName) { return get(HardwareDevice.class, deviceName); }

    /** Every configuration name this device object was looked up under. */
    public Set<String> getNamesOf(HardwareDevice device) {
        Set<String> out = new LinkedHashSet<>();
        for (Map.Entry<String, HardwareDevice> e : cache.entrySet())
            if (e.getValue() == device) out.add(e.getKey().substring(0, e.getKey().indexOf('|')));
        return out;
    }

    @SuppressWarnings("unchecked")
    public <T> List<T> getAll(Class<? extends T> classOrInterface) {
        List<T> out = new ArrayList<>();
        if (classOrInterface == LynxModule.class) { out.add((T) hub); return out; }
        if (classOrInterface == VoltageSensor.class) { out.add((T) voltage); return out; }
        for (String n : names().keySet()) { T t = tryGet(classOrInterface, n); if (t != null) out.add(t); }
        return out;
    }

    public SortedSet<String> getAllNames(Class<? extends HardwareDevice> c) {
        SortedSet<String> s = new TreeSet<>();
        for (String n : names().keySet()) if (tryGet(c, n) != null) s.add(n);
        return s;
    }

    public Iterator<HardwareDevice> iterator() { return getAll(HardwareDevice.class).iterator(); }
    public int size() { return names().size(); }
}
