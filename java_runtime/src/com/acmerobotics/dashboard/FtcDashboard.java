package com.acmerobotics.dashboard;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** FTC Dashboard is accepted; nothing is sent to a browser (the simulator shows the normal telemetry). */
public class FtcDashboard {
    private static final FtcDashboard ONE = new FtcDashboard();
    public static FtcDashboard getInstance() { return ONE; }
    public static void start(Object context) { }
    public Telemetry getTelemetry() { return new ftcsim.SilentTelemetry(); }
    public void sendTelemetryPacket(TelemetryPacket p) { }
    public void clearTelemetry() { }
    public int getTelemetryTransmissionInterval() { return 100; }
    public void setTelemetryTransmissionInterval(int ms) { }
    public void updateConfig() { }
    public void startCameraStream(Object source, double maxFps) { }
    public void stopCameraStream() { }
    public void setImageQuality(int q) { }
    public boolean isEnabled() { return true; }
}
