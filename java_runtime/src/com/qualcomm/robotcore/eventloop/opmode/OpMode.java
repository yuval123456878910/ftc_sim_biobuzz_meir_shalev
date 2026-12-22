package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import ftcsim.Bridge;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Iterative OpMode: init(), init_loop(), start(), loop(), stop(). One loop() per physics step. */
public abstract class OpMode {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public Gamepad gamepad1, gamepad2;
    public double time = 0;
    /** Shared between OpModes: what the autonomous puts here, the TeleOp after it can read. */
    public static final java.util.HashMap<String, Object> blackboard = new java.util.HashMap<>();
    public int msStuckDetectInit = 5000, msStuckDetectInitLoop = 5000, msStuckDetectStart = 5000,
            msStuckDetectLoop = 5000, msStuckDetectStop = 1000;
    protected boolean stopRequestedByOpMode = false;
    private double runtimeStart = 0;

    public abstract void init();
    public void init_loop() { }
    public void start() { }
    public abstract void loop();
    public void stop() { }

    public double getRuntime() { return Bridge.time - runtimeStart; }
    public void resetRuntime() { runtimeStart = Bridge.time; }
    public final void requestOpModeStop() { stopRequestedByOpMode = true; Bridge.requestStop(); }
    public void updateTelemetry(Telemetry t) { t.update(); }

    private boolean running() { return !Bridge.stopRequested && !stopRequestedByOpMode; }
    private void tick() {
        time = getRuntime();
        if (telemetry instanceof ftcsim.SimTelemetry) ((ftcsim.SimTelemetry) telemetry).autoUpdate();
        else telemetry.update();
        Bridge.sync();
        time = getRuntime();
    }

    /** Called by the simulator's Java runner. */
    public void internalRun() throws Exception {
        Bridge.autoSync = false;
        resetRuntime();
        init();
        tick();
        while (!Bridge.started && running()) { init_loop(); tick(); }
        if (!running()) { stop(); telemetry.update(); return; }
        resetRuntime();
        start();
        tick();
        while (running()) { loop(); tick(); }
        stop();
        telemetry.update();
    }
}
