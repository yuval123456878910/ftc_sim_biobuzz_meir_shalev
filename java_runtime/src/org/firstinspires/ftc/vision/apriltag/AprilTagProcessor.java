package org.firstinspires.ftc.vision.apriltag;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import ftcsim.SimVision;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.vision.VisionProcessor;

import java.util.ArrayList;

public abstract class AprilTagProcessor implements VisionProcessor {
    public static final int THREADS_DEFAULT = 3;
    public enum TagFamily { TAG_16h5, TAG_25h9, TAG_36h10, TAG_36h11, TAG_standard41h12, TAG_standard52h13 }
    public enum PoseSolver { APRILTAG_BUILTIN, OPENCV_ITERATIVE, OPENCV_SOLVEPNP_EPNP, OPENCV_IPPE, OPENCV_IPPE_SQUARE, OPENCV_SQPNP }

    public static AprilTagProcessor easyCreateWithDefaults() { return new Builder().build(); }

    public static class Builder {
        final SimVision.AprilTags p = new SimVision.AprilTags();
        public Builder setTagLibrary(AprilTagLibrary lib) { p.library = lib; return this; }
        public Builder setTagFamily(TagFamily f) { return this; }
        /** The pose is computed with these lens values (pixels at the stream resolution) instead of the calibration. */
        public Builder setLensIntrinsics(double fx, double fy, double cx, double cy) { p.lens = new double[]{fx, fy, cx, cy}; return this; }
        public Builder setDrawAxes(boolean b) { return this; }
        public Builder setDrawCubeProjection(boolean b) { return this; }
        public Builder setDrawTagOutline(boolean b) { return this; }
        public Builder setDrawTagID(boolean b) { return this; }
        public Builder setOutputUnits(DistanceUnit d, AngleUnit a) { p.distUnit = d; p.angleUnit = a; return this; }
        public Builder setNumThreads(int n) { return this; }
        public Builder setSuppressCalibrationWarnings(boolean b) { return this; }
        /** Where the camera is on the robot (FTC robot frame: x right, y forward, z up; pitch -90 = level).
         *  robotPose is worked out from the tag the camera saw, the tag library and THIS: a wrong value here
         *  gives a wrong robotPose, like on the real robot. */
        public Builder setCameraPose(Position position, YawPitchRollAngles orientation) {
            p.cameraPoseSet = true;
            Position in = position.toUnit(DistanceUnit.INCH);
            p.cameraPose = new double[]{in.x, in.y, in.z, orientation.getYaw(AngleUnit.DEGREES),
                    orientation.getPitch(AngleUnit.DEGREES), orientation.getRoll(AngleUnit.DEGREES)};
            return this;
        }
        public AprilTagProcessor build() { return p; }
    }

    public abstract void setDecimation(float decimation);
    public abstract void setPoseSolver(PoseSolver poseSolver);
    public abstract int getPerTagAvgPoseSolveTime();
    public abstract ArrayList<AprilTagDetection> getDetections();
    public abstract ArrayList<AprilTagDetection> getFreshDetections();
}
