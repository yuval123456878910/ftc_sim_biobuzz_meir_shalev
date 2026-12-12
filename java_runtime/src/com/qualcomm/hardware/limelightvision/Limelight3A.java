package com.qualcomm.hardware.limelightvision;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import ftcsim.Bridge;
import ftcsim.SimClock;

import java.util.ArrayList;
import java.util.List;

/**
 * Simulated Limelight 3A. It is a "camera" device in the robot config; its AprilTag pipeline uses the
 * simulator's camera view (position, direction, field of view and range come from the editor).
 * Only fiducial (AprilTag) results are simulated; color / neural pipelines return no targets.
 */
public class Limelight3A implements HardwareDevice {
    private final String name;
    private boolean running = false;
    private int pipeline = 0;
    private double pollHz = 100;
    private double lastTime = -1;
    private LLResult last = null;

    public Limelight3A(String name) { this.name = name; }

    public boolean pipelineSwitch(int index) { pipeline = index; return true; }
    public void start() { running = true; }
    public void stop() { running = false; }
    public void pause() { running = false; }
    public boolean isRunning() { return running; }
    public boolean isConnected() { return true; }
    public void setPollRateHz(int hz) { pollHz = hz; }
    public long getTimeSinceLastUpdate() { return 0; }
    public boolean updateRobotOrientation(double yawDeg) { return true; }
    public boolean reloadPipeline() { return true; }
    public LLStatus getStatus() { return new LLStatus(pipeline); }

    /** Newest result, or null before start(). Tags are read from the simulator once per tick. */
    public LLResult getLatestResult() {
        if (!running) return null;
        if (last != null && Bridge.time == lastTime) return last;
        lastTime = Bridge.time;
        String r = Bridge.call("A", name);
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        double[] robot = {0, 0, 0};
        if (!r.isEmpty()) {
            String[] recs = r.split("\u001e");
            String[] rp = recs[0].split(" ");
            for (int k = 0; k < 3; k++) robot[k] = Double.parseDouble(rp[k]);
            for (int i = 1; i < recs.length; i++) {
                String[] f = recs[i].split(" ");
                double[] v = new double[9];
                for (int k = 0; k < 9; k++) v[k] = Double.parseDouble(f[1 + k]);
                tags.add(new LLResultTypes.FiducialResult(Integer.parseInt(f[0]), v));
            }
        }
        last = new LLResult(pipeline, tags, robot, SimClock.nanos());
        return last;
    }

    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public String getDeviceName() { return "Limelight 3A"; }
    public String getConnectionInfo() { return "sim " + name; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { running = false; }
}
