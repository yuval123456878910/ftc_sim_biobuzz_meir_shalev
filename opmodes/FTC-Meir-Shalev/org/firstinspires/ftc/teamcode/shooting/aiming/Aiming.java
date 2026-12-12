package org.firstinspires.ftc.teamcode.shooting.aiming;

public class Aiming {
    private static final double GRAVITY = 32.174;
    private static final double LAUNCH_HEIGHT = 0.3608;
    private static final double TARGET_HEIGHT = 4.23;
    private static final double HIVE_X = 0;
    private static final double HIVE_Y = 0;
    private static final double ANGLE_DEG = 55;
    private static final double FLYWHEEL_RADIUS_FT = 0.1667;
    private static final double TICKS_PER_REV = 28;
    private static final double MOTOR_MAX_RPM = 6000;
    private static final double MAX_TICKS_PER_SECOND = MOTOR_MAX_RPM / 60.0 * TICKS_PER_REV;
    private static final double EFFICIENCY = 0.6;
    private static final double SPEED_SCALE = 0.95;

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



