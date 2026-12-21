package org.firstinspires.ftc.teamcode.shooting.aiming;

public class Aiming {
    private static final double GRAVITY = 32.174;
    private static final double LAUNCH_HEIGHT = 0.3608;
    // Center of the HIVE top-cell opening (59.5 in). Was 4.23 ft = 50.8 in, BELOW the opening
    // (it starts at 53.5 in), so every shot was aimed too low.
    private static final double TARGET_HEIGHT = 4.96;
    /** Closer than this (ft, robot center to opening) no speed scores reliably at ANGLE_DEG. */
    public static final double MIN_DISTANCE_FT = 4.5;

    /**
     * Flywheel ticks/s that SCORE, measured with the simulator's Shot tuner (gravity + air drag +
     * the real opening), middle of the scoring range. Distance = ROBOT CENTER to the HIVE opening
     * center, flat, in feet. The physics formula below came out 10-20% too slow = shots too low.
     * Closer than 4.5 ft the speed that scores climbs very fast (4.25 ft needs ~1600-2000).
     * Beyond 7 ft the field ends; the last value is kept.
     */
    private static final double[][] SHOT_TABLE = {
        {4.50, 1320}, {4.75, 1185}, {5.00, 1110}, {5.25, 1055}, {5.50, 1030},
        {6.00, 1005}, {6.50, 995}, {7.00, 1000},
    };

    /** Ticks/s for this distance (robot center to opening, ft), from SHOT_TABLE in between. */
    public static double ticksForDistance(double distanceFt) {
        if (distanceFt <= SHOT_TABLE[0][0]) return SHOT_TABLE[0][1];
        for (int i = 1; i < SHOT_TABLE.length; i++) {
            if (distanceFt <= SHOT_TABLE[i][0]) {
                double[] a = SHOT_TABLE[i - 1], b = SHOT_TABLE[i];
                double f = (distanceFt - a[0]) / (b[0] - a[0]);
                return Math.min(a[1] + f * (b[1] - a[1]), MAX_TICKS_PER_SECOND);
            }
        }
        return Math.min(SHOT_TABLE[SHOT_TABLE.length - 1][1], MAX_TICKS_PER_SECOND);
    }

    /** Ball exit speed (ft/s) at that flywheel speed, for telemetry (same model as below). */
    public static double launchSpeedFromTicks(double ticks) {
        return ticks / TICKS_PER_REV * 2 * Math.PI * EFFICIENCY * FLYWHEEL_RADIUS_FT / SPEED_SCALE;
    }
    private static final double HIVE_X = 0;
    private static final double HIVE_Y = 0;
    private static final double ANGLE_DEG = 55;
    private static final double FLYWHEEL_RADIUS_FT = 0.1667;
    private static final double TICKS_PER_REV = 28;
    private static final double MOTOR_MAX_RPM = 10000;
    private static final double MAX_TICKS_PER_SECOND = MOTOR_MAX_RPM / 60.0 * TICKS_PER_REV;
    private static final double EFFICIENCY = 0.6;
    // Was 0.95. +2%: the formula has no air drag, so from 5-6 ft it came out a little slow
    // (sim: 928 ticks/s at 5 ft, 940 needed). Fine-tune live with the D-pad speed trim.
    private static final double SPEED_SCALE = 0.97;

    public static double distanceToHive(double robotX, double robotY) {
        double dx = HIVE_X - robotX;
        double dy = HIVE_Y - robotY;
        return Math.sqrt(dx * dx + dy * dy);
    }

    public static double launchSpeed(double distance) {
        double angle = Math.toRadians(ANGLE_DEG);
        double rise = TARGET_HEIGHT - LAUNCH_HEIGHT;
        double denominator = 2 * Math.pow(Math.cos(angle), 2) * (distance * Math.tan(angle) - rise);
        if (denominator <= 0) {
            return -1;
        }
        return Math.sqrt(GRAVITY * distance * distance / denominator);
    }

    public static double headingError(double robotX, double robotY, double robotYaw) {
        double target = Math.atan2(HIVE_Y - robotY, HIVE_X - robotX);
        double error = target - robotYaw;
        while (error > Math.PI) error -= 2 * Math.PI;
        while (error < -Math.PI) error += 2 * Math.PI;
        return error;
    }

    public static double motorTicksPerSecond(double launchSpeed) {
        if (launchSpeed < 0) {
            return 0;
        }
        double radiansPerSecond = launchSpeed * SPEED_SCALE / (EFFICIENCY * FLYWHEEL_RADIUS_FT);
        double ticks = radiansPerSecond / (2 * Math.PI) * TICKS_PER_REV;
        return Math.min(ticks, MAX_TICKS_PER_SECOND);
    }
}



