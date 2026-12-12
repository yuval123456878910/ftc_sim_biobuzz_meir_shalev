package ftcsim;

/** Simulation time in nanoseconds (advances only when the simulator steps). */
public final class SimClock {
    public static long nanos() { return (long) (Bridge.time * 1e9); }
}
