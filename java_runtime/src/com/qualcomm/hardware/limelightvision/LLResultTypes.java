package com.qualcomm.hardware.limelightvision;

import org.firstinspires.ftc.robotcore.external.navigation.*;

import ftcsim.SimClock;

public class LLResultTypes {
    /**
     * One AprilTag. Limelight camera space is x = right, y = down, z = forward (meters);
     * tx is + to the RIGHT and ty + UP, in degrees.
     */
    public static class FiducialResult {
        private final int id;
        private final double x, y, z, yaw, pitch, roll, range, bearing, elevation;   // FTC pose: inches / degrees

        FiducialResult(int id, double[] v) {
            this.id = id;
            x = v[0]; y = v[1]; z = v[2]; yaw = v[3]; pitch = v[4]; roll = v[5];
            range = v[6]; bearing = v[7]; elevation = v[8];
        }

        double distanceM() { return range * 0.0254; }
        public int getFiducialId() { return id; }
        public String getFamily() { return "36h11"; }
        public double getSkew() { return 0; }
        public double getTargetXDegrees() { return -bearing; }
        public double getTargetYDegrees() { return elevation; }
        public double getTargetXDegreesNoCrosshair() { return -bearing; }
        public double getTargetYDegreesNoCrosshair() { return elevation; }
        public double getTargetXPixels() { return 640 + (-bearing) * 640 / 27.25; }
        public double getTargetYPixels() { return 480 - elevation * 480 / 21.0; }
        /** Rough tag area in % of the image (6.5 in tag, 54.5 x 42 degree field of view). */
        public double getTargetArea() {
            double deg = Math.toDegrees(2 * Math.atan(3.25 / Math.max(range, 1)));
            return 100 * deg * deg / (54.5 * 42.0);
        }
        private static YawPitchRollAngles ang(double y, double p, double r) {
            return new YawPitchRollAngles(AngleUnit.DEGREES, y, p, r, SimClock.nanos());
        }
        public Pose3D getTargetPoseCameraSpace() {
            return new Pose3D(new Position(DistanceUnit.METER, x * 0.0254, -z * 0.0254, y * 0.0254, SimClock.nanos()),
                    ang(yaw, pitch, roll));
        }
        public Pose3D getCameraPoseTargetSpace() {
            return new Pose3D(new Position(DistanceUnit.METER, -x * 0.0254, z * 0.0254, -y * 0.0254, SimClock.nanos()),
                    ang(-yaw, -pitch, -roll));
        }
        public Pose3D getTargetPoseRobotSpace() { return getTargetPoseCameraSpace(); }
        public Pose3D getRobotPoseTargetSpace() { return getCameraPoseTargetSpace(); }
        public Pose3D getRobotPoseFieldSpace() { return null; }
    }

    public static class ColorResult { public double getTargetAreaPercent() { return 0; } public double getTargetXDegrees() { return 0; } public double getTargetYDegrees() { return 0; } public double getTargetArea() { return 0; } }
    public static class DetectorResult { public double getTargetArea() { return 0; } public String getClassName() { return ""; } public double getConfidence() { return 0; } public double getTargetXDegrees() { return 0; } public double getTargetYDegrees() { return 0; } }
    public static class ClassifierResult { public String getClassName() { return ""; } public double getConfidence() { return 0; } }
    public static class BarcodeResult { public String getData() { return ""; } public String getFamily() { return ""; } }
}
