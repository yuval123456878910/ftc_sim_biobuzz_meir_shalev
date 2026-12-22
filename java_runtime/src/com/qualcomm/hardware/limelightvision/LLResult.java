package com.qualcomm.hardware.limelightvision;

import org.firstinspires.ftc.robotcore.external.navigation.*;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class LLResult {
    private final int pipeline;
    private final List<LLResultTypes.FiducialResult> fiducials;
    private final Pose3D botpose;
    private final long nanos;

    LLResult(int pipeline, List<LLResultTypes.FiducialResult> fiducials, double[] robot, long nanos) {
        this.pipeline = pipeline;
        this.fiducials = fiducials;
        this.nanos = nanos;
        // MegaTag-style robot pose (meters, field center origin) - only when a tag is in view
        this.botpose = new Pose3D(new Position(DistanceUnit.METER, robot[0] * 0.0254, robot[1] * 0.0254, 0, nanos),
                new YawPitchRollAngles(AngleUnit.DEGREES, Math.toDegrees(robot[2]), 0, 0, nanos));
    }

    public boolean isValid() { return true; }
    public int getPipelineIndex() { return pipeline; }
    public List<LLResultTypes.FiducialResult> getFiducialResults() { return fiducials; }
    public List<LLResultTypes.ColorResult> getColorResults() { return Collections.emptyList(); }
    public List<LLResultTypes.DetectorResult> getDetectorResults() { return Collections.emptyList(); }
    public List<LLResultTypes.ClassifierResult> getClassifierResults() { return Collections.emptyList(); }
    public List<LLResultTypes.BarcodeResult> getBarcodeResults() { return Collections.emptyList(); }
    private LLResultTypes.FiducialResult first() { return fiducials.isEmpty() ? null : fiducials.get(0); }
    public double getTx() { return first() == null ? 0 : first().getTargetXDegrees(); }
    public double getTy() { return first() == null ? 0 : first().getTargetYDegrees(); }
    public double getTxNC() { return getTx(); }
    public double getTyNC() { return getTy(); }
    public double getTa() { return first() == null ? 0 : first().getTargetArea(); }
    public Pose3D getBotpose() { return fiducials.isEmpty() ? null : botpose; }
    public Pose3D getBotpose_MT2() { return getBotpose(); }
    public int getBotposeTagCount() { return fiducials.size(); }
    public double getBotposeAvgDist() {
        double s = 0;
        for (LLResultTypes.FiducialResult f : fiducials) s += f.distanceM();
        return fiducials.isEmpty() ? 0 : s / fiducials.size();
    }
    public long getStaleness() { return 0; }
    public double[] getPythonOutput() { return new double[8]; }
    public double getCaptureLatency() { return 0; }
    public double getTargetingLatency() { return 0; }
    public double getParseLatency() { return 0; }
    public double getTimestamp() { return nanos / 1e9; }
    public long getControlHubTimeStamp() { return nanos / 1000000L; }
}
