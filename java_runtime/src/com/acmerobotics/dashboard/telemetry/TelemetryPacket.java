package com.acmerobotics.dashboard.telemetry;

import com.acmerobotics.dashboard.canvas.Canvas;
import java.util.Map;

public class TelemetryPacket {
    private final Canvas canvas = new Canvas();
    public TelemetryPacket() { }
    public TelemetryPacket(boolean drawDefaultField) { }
    public void put(String key, Object value) { }
    public void putAll(Map<String, Object> map) { }
    public void addLine(String line) { }
    public void clearLines() { }
    public void addTimestamp() { }
    public Canvas field() { return canvas; }
    public Canvas fieldOverlay() { return canvas; }
}
