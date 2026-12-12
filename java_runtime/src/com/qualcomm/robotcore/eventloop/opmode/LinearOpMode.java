package com.qualcomm.robotcore.eventloop.opmode;

import ftcsim.Bridge;

/** Linear OpMode. opModeIsActive(), idle(), sleep() and waitForStart() each let the simulator run. */
public abstract class LinearOpMode extends OpMode {
    public abstract void runOpMode() throws InterruptedException;

    @Override public final void init() { }
    @Override public final void init_loop() { }
    @Override public final void start() { }
    @Override public final void loop() { }
    @Override public final void stop() { }

    public void waitForStart() {
        while (!Bridge.started && !Bridge.stopRequested) Bridge.sync();
        resetRuntime();
    }
    public final void idle() { Bridge.sync(); }
    public final void sleep(long milliseconds) {
        double end = Bridge.time + milliseconds / 1000.0;
        while (Bridge.time < end - 1e-9 && !Bridge.stopRequested) Bridge.sync();
    }
    public final boolean opModeIsActive() {
        if (Bridge.stopRequested || !Bridge.started) return false;
        Bridge.sync();
        return !Bridge.stopRequested;
    }
    public final boolean opModeInInit() {
        if (Bridge.started || Bridge.stopRequested) return false;
        Bridge.sync();
        return !Bridge.started && !Bridge.stopRequested;
    }
    public final boolean isStarted() { Bridge.poll(); return Bridge.started; }
    public final boolean isStopRequested() { Bridge.poll(); return Bridge.stopRequested || Thread.currentThread().isInterrupted(); }

    @Override
    public void internalRun() throws Exception {
        Bridge.autoSync = true;
        resetRuntime();
        try {
            runOpMode();
        } catch (InterruptedException e) {
            // stop requested
        }
    }
}
