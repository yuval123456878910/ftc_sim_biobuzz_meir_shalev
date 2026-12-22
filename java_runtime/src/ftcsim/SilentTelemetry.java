package ftcsim;

/** Telemetry that is not shown (FTC Dashboard's browser telemetry). */
public class SilentTelemetry extends SimTelemetry {
    @Override public boolean update() { if (isAutoClear()) clear(); return true; }
    @Override public void autoUpdate() { update(); }
}
