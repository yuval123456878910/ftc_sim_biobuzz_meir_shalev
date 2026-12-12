package ftcsim;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.*;
import org.opencv.core.Point;

import java.util.*;

public final class SimVision {
    public static class Portal extends VisionPortal {
        final CameraName camera;
        final Map<VisionProcessor, Boolean> enabled = new LinkedHashMap<>();
        boolean streaming = true;
        public Portal(CameraName camera, List<VisionProcessor> processors) {
            this.camera = camera;
            for (VisionProcessor p : processors) {
                enabled.put(p, true);
                if (p instanceof AprilTags) ((AprilTags) p).portal = this;
            }
        }
        String cameraName() { return camera instanceof WebcamName ? ((WebcamName) camera).getDeviceName() : ""; }
        public void setProcessorEnabled(VisionProcessor p, boolean e) { enabled.put(p, e); }
        public boolean getProcessorEnabled(VisionProcessor p) { return enabled.getOrDefault(p, false); }
        public CameraState getCameraState() { return streaming ? CameraState.STREAMING : CameraState.CAMERA_DEVICE_READY; }
        public void saveNextFrameRaw(String f) { }
        public void stopStreaming() { streaming = false; }
        public void resumeStreaming() { streaming = true; }
        public void stopLiveView() { }
        public void resumeLiveView() { }
        public float getFps() { return 30f; }
        public CameraName getActiveCamera() { return camera; }
        public void setActiveCamera(WebcamName w) { }
        public void close() { streaming = false; }
    }

    public static class AprilTags extends AprilTagProcessor {
        public AprilTagLibrary library = AprilTagGameDatabase.getCurrentGameTagLibrary();
        public DistanceUnit distUnit = DistanceUnit.INCH;
        public AngleUnit angleUnit = AngleUnit.DEGREES;
        public boolean cameraPoseSet = false;
        Portal portal;
        double lastTime = -1;

        public void setDecimation(float d) { }
        public void setPoseSolver(PoseSolver s) { }
        public int getPerTagAvgPoseSolveTime() { return 2; }

        public ArrayList<AprilTagDetection> getDetections() {
            ArrayList<AprilTagDetection> out = new ArrayList<>();
            if (portal == null || !portal.streaming || !portal.getProcessorEnabled(this)) return out;
            String r = Bridge.call("A", portal.cameraName());
            if (r.isEmpty()) return out;
            String[] recs = r.split("\u001e");
            String[] robot = recs[0].split(" ");     // robot field pose: x y heading(rad)
            Pose3D robotPose = new Pose3D(
                    new Position(distUnit, distUnit.fromInches(Double.parseDouble(robot[0])), distUnit.fromInches(Double.parseDouble(robot[1])), 0, SimClock.nanos()),
                    new YawPitchRollAngles(AngleUnit.RADIANS, Double.parseDouble(robot[2]), 0, 0, SimClock.nanos()));
            for (int i = 1; i < recs.length; i++) {
                String[] f = recs[i].split(" ");
                int id = Integer.parseInt(f[0]);
                double[] v = new double[9];
                for (int k = 0; k < 9; k++) v[k] = Double.parseDouble(f[1 + k]);
                AprilTagPoseFtc pose = new AprilTagPoseFtc(distUnit.fromInches(v[0]), distUnit.fromInches(v[1]), distUnit.fromInches(v[2]),
                        angleUnit.fromDegrees(v[3]), angleUnit.fromDegrees(v[4]), angleUnit.fromDegrees(v[5]),
                        distUnit.fromInches(v[6]), angleUnit.fromDegrees(v[7]), angleUnit.fromDegrees(v[8]));
                AprilTagMetadata meta = library.lookupTag(id);
                out.add(new AprilTagDetection(id, 0, 50f, new Point(320, 240), new Point[0], meta,
                        meta == null ? null : pose, new AprilTagPoseRaw(v[0], v[2], v[1]),
                        meta == null || !cameraPoseSet ? null : robotPose, SimClock.nanos()));
            }
            return out;
        }

        public ArrayList<AprilTagDetection> getFreshDetections() {
            if (Bridge.time == lastTime) return null;
            lastTime = Bridge.time;
            return getDetections();
        }
    }
}
