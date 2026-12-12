package com.qualcomm.hardware.limelightvision;

public class LLStatus {
    private final int pipeline;
    LLStatus(int pipeline) { this.pipeline = pipeline; }
    public int getPipelineIndex() { return pipeline; }
    public String getPipelineType() { return "pipe_fiducial"; }
    public double getFps() { return 90; }
    public double getTemp() { return 40; }
    public double getCpu() { return 20; }
    public String getName() { return "limelight"; }
    @Override public String toString() { return "LLStatus(sim, pipeline " + pipeline + ")"; }
}
