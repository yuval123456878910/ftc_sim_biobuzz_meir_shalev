package ftcsim;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.*;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.*;
import org.opencv.core.Point;

import java.util.*;
import java.util.concurrent.TimeUnit;

public final class SimVision {
    static final java.util.List<Portal> portals = new java.util.ArrayList<>();
    private static int tick = 0;

    /** Every few OpMode loops: new camera frames go to the team's own vision processors. */
    static void tickProcessors() {
        if (portals.isEmpty() || ++tick % 2 != 0) return;
        for (Portal p : new java.util.ArrayList<>(portals)) p.feed();
    }

    public static class Portal extends VisionPortal {
        CameraName camera;                       // for a switchable camera: the one in use
        final Map<VisionProcessor, Boolean> enabled = new LinkedHashMap<>();
        boolean streaming = true;
        final List<VisionProcessor> custom = new java.util.ArrayList<>();
        double lastFrame = -1;
        int width = 640, height = 480;
        public Portal(CameraName camera, List<VisionProcessor> processors) { this(camera, processors, null); }
        public Portal(CameraName camera, List<VisionProcessor> processors, android.util.Size size) {
            this.camera = camera instanceof SimSwitchableCamera ? ((SimSwitchableCamera) camera).getMembers()[0] : camera;
            if (size != null) { width = size.getWidth(); height = size.getHeight(); }
            for (VisionProcessor p : processors) {
                enabled.put(p, true);
                if (!(p instanceof AprilTags)) {
                    custom.add(p);
                    p.init(width, height, null);
                }
                if (!portals.contains(this)) portals.add(this);
                if (p instanceof AprilTags) {
                    AprilTags t = (AprilTags) p;
                    t.portal = this;
                    Bridge.call("W", cameraName(), Float.toString(t.decimation), Integer.toString(width));
                    if (t.lens != null) {        // given for the code's picture size; the simulator's is 640x480
                        double k = 640.0 / width;
                        Bridge.call("I", cameraName(), Double.toString(t.lens[0] * k), Double.toString(t.lens[1] * k),
                                Double.toString(t.lens[2] * k), Double.toString((t.lens[3] - height / 2.0) * k + 240));
                    }
                    if (t.cameraPose != null) {
                        double[] q = t.cameraPose;
                        Bridge.call("P", cameraName(), Double.toString(q[0]), Double.toString(q[1]), Double.toString(q[2]),
                                Double.toString(q[3]), Double.toString(q[4]), Double.toString(q[5]));
                    }
                }
            }
        }
        String cameraName() { return camera instanceof WebcamName ? ((WebcamName) camera).getDeviceName() : ""; }

        /** A new camera frame since the last look: hand it to the team's own processors. */
        void feed() {
            if (!streaming || custom.isEmpty()) return;
            boolean any = false;
            for (VisionProcessor p : custom) any |= enabled.getOrDefault(p, false);
            if (!any) return;
            String[] f = Bridge.call("Y", cameraName(), "frame").split(" ");
            if (f.length < 4) return;
            double t = Double.parseDouble(f[0]);
            if (t <= lastFrame) return;
            lastFrame = t;
            double mean = Double.parseDouble(f[1]), spread = Double.parseDouble(f[2]);
            org.opencv.core.Mat frame = org.opencv.core.Mat.simFrame(width, height, mean, mean, mean, spread);
            for (VisionProcessor p : custom)
                if (enabled.getOrDefault(p, false)) p.processFrame(frame, (long) (t * 1e9));
        }
        public void setProcessorEnabled(VisionProcessor p, boolean e) { enabled.put(p, e); }
        public boolean getProcessorEnabled(VisionProcessor p) { return enabled.getOrDefault(p, false); }
        public CameraState getCameraState() { return streaming ? CameraState.STREAMING : CameraState.CAMERA_DEVICE_READY; }
        public void saveNextFrameRaw(String f) { }
        public void stopStreaming() { streaming = false; }
        public void resumeStreaming() { streaming = true; }
        public void stopLiveView() { }
        public void resumeLiveView() { }
        private float fps = -1;
        private double fpsTime = -1;
        public float getFps() {
            if (fpsTime == Bridge.time && fps >= 0) return fps;          // asked again in the same physics step
            String r = Bridge.call("J", cameraName());
            fps = r.isEmpty() ? 30f : (float) Double.parseDouble(r);
            fpsTime = Bridge.time;
            return fps;
        }
        final Exposure exposure = new Exposure(this);
        final Gain gain = new Gain(this);
        final Focus focus = new Focus();
        final WhiteBalance whiteBalance = new WhiteBalance();
        final Ptz ptz = new Ptz();
        public <T extends CameraControl> T getCameraControl(Class<T> type) {
            Object c = type == ExposureControl.class ? exposure : type == GainControl.class ? gain
                    : type == FocusControl.class ? focus : type == WhiteBalanceControl.class ? whiteBalance
                    : type == PtzControl.class ? ptz : null;
            return c == null ? null : type.cast(c);
        }
        public CameraName getActiveCamera() { return camera; }
        public void setActiveCamera(WebcamName w) { camera = w; }
        public void close() { streaming = false; portals.remove(this); }
    }

    /** Manual exposure goes to the simulated camera: shorter = less blur while moving. Auto = the robot config's value. */
    static class Exposure implements ExposureControl {
        final Portal portal;
        Mode mode = Mode.Auto;
        long micros = 15000;
        boolean aePriority = false;
        Exposure(Portal p) { portal = p; }
        void send() { Bridge.call("E", portal.cameraName(), mode == Mode.Manual ? Double.toString(micros / 1000.0) : "-1"); }
        public Mode getMode() { return mode; }
        public boolean setMode(Mode m) {
            if (m != Mode.Auto && m != Mode.Manual && m != Mode.AperturePriority) return false;
            mode = m;
            send();
            return true;
        }
        public boolean isModeSupported(Mode m) { return m == Mode.Auto || m == Mode.Manual || m == Mode.AperturePriority; }
        public long getMinExposure(TimeUnit u) { return u.convert(1, TimeUnit.MILLISECONDS); }
        public long getMaxExposure(TimeUnit u) { return u.convert(204, TimeUnit.MILLISECONDS); }
        public long getExposure(TimeUnit u) { return u.convert(micros, TimeUnit.MICROSECONDS); }
        public boolean setExposure(long d, TimeUnit u) {
            micros = Math.max(1000, Math.min(204000, u.toMicros(d)));
            if (mode == Mode.Manual) send();
            return true;
        }
        public boolean isExposureSupported() { return true; }
        public boolean getAePriority() { return aePriority; }
        public boolean setAePriority(boolean p) { aePriority = p; return true; }
    }

    /** Gain goes to the simulated sensor: brighter picture, but more noise. */
    static class Gain implements GainControl {
        final Portal portal;
        int gain = 0;
        Gain(Portal p) { portal = p; }
        public int getMinGain() { return 0; }
        public int getMaxGain() { return 255; }
        public int getGain() { return gain; }
        public boolean setGain(int g) {
            gain = Math.max(0, Math.min(255, g));
            Bridge.call("G", portal.cameraName(), Integer.toString(gain));
            return true;
        }
    }

    /** The goBILDA lenses are turned by hand (robot config: Focus (in)): no focus control from code. */
    static class Focus implements FocusControl {
        public Mode getMode() { return Mode.Fixed; }
        public boolean setMode(Mode m) { return m == Mode.Fixed; }
        public boolean isModeSupported(Mode m) { return m == Mode.Fixed; }
        public double getMinFocusLength() { return 0; }
        public double getMaxFocusLength() { return 0; }
        public double getFocusLength() { return 0; }
        public boolean setFocusLength(double f) { return false; }
        public boolean isFocusLengthSupported() { return false; }
    }

    static class WhiteBalance implements WhiteBalanceControl {
        Mode mode = Mode.AUTO;
        int temp = 4600;
        public Mode getMode() { return mode; }
        public boolean setMode(Mode m) { mode = m; return true; }
        public int getMinWhiteBalanceTemperature() { return 2800; }
        public int getMaxWhiteBalanceTemperature() { return 6500; }
        public int getWhiteBalanceTemperature() { return temp; }
        public boolean setWhiteBalanceTemperature(int t) { temp = t; return true; }
    }

    static class Ptz implements PtzControl {
        PanTiltHolder pt = new PanTiltHolder();
        int zoom = 100;
        public PanTiltHolder getPanTilt() { return pt; }
        public boolean setPanTilt(PanTiltHolder p) { pt = p; return true; }
        public PanTiltHolder getMinPanTilt() { return new PanTiltHolder(); }
        public PanTiltHolder getMaxPanTilt() { return new PanTiltHolder(); }
        public int getZoom() { return zoom; }
        public boolean setZoom(int z) { zoom = z; return true; }
        public int getMinZoom() { return 100; }
        public int getMaxZoom() { return 100; }
    }

    public static class AprilTags extends AprilTagProcessor {
        public AprilTagLibrary library = AprilTagGameDatabase.getCurrentGameTagLibrary();
        public DistanceUnit distUnit = DistanceUnit.INCH;
        public AngleUnit angleUnit = AngleUnit.DEGREES;
        public boolean cameraPoseSet = false;
        public double[] lens = null;        // setLensIntrinsics(fx, fy, cx, cy)
        public double[] cameraPose = null;  // setCameraPose: x y z (in) yaw pitch roll (deg), FTC robot frame
        Portal portal;
        double lastTime = -1;

        public void setDecimation(float d) {     // the simulator looks for tags in a picture made this much smaller
            decimation = d;
            if (portal != null) Bridge.call("W", portal.cameraName(), Float.toString(d), Integer.toString(portal.width));
        }
        float decimation = 2f;
        public void setPoseSolver(PoseSolver s) { }
        public int getPerTagAvgPoseSolveTime() { return 2; }

        private ArrayList<AprilTagDetection> cache = null;
        private double cacheTime = -1;

        public ArrayList<AprilTagDetection> getDetections() {
            ArrayList<AprilTagDetection> out = new ArrayList<>();
            if (portal == null || !portal.streaming || !portal.getProcessorEnabled(this)) return out;
            if (cacheTime == Bridge.time && cache != null) return new ArrayList<>(cache);   // same physics step
            String r = Bridge.call("A", portal.cameraName());
            if (r.isEmpty()) { cache = out; cacheTime = Bridge.time; return new ArrayList<>(out); }
            String[] recs = r.split("\u001e");
            for (int i = 1; i < recs.length; i++) {
                String[] f = recs[i].split(" ");
                // robot field pose (x y heading-rad) worked out from this tag + tag library + setCameraPose, or "nan"
                Pose3D robotPose = null;
                if (f.length >= 13 && !f[10].equals("nan")) {
                    robotPose = new Pose3D(
                        new Position(distUnit, distUnit.fromInches(Double.parseDouble(f[10])), distUnit.fromInches(Double.parseDouble(f[11])), 0, SimClock.nanos()),
                        new YawPitchRollAngles(AngleUnit.RADIANS, Double.parseDouble(f[12]), 0, 0, SimClock.nanos()));
                }
                int id = Integer.parseInt(f[0]);
                double[] v = new double[9];
                for (int k = 0; k < 9; k++) v[k] = Double.parseDouble(f[1 + k]);
                AprilTagPoseFtc pose = new AprilTagPoseFtc(distUnit.fromInches(v[0]), distUnit.fromInches(v[1]), distUnit.fromInches(v[2]),
                        angleUnit.fromDegrees(v[3]), angleUnit.fromDegrees(v[4]), angleUnit.fromDegrees(v[5]),
                        distUnit.fromInches(v[6]), angleUnit.fromDegrees(v[7]), angleUnit.fromDegrees(v[8]));
                AprilTagMetadata meta = library.lookupTag(id);
                // the tag's center in the picture: sent for 640x480, scaled to the size the code asked for
                Point center = new Point(portal.width / 2.0, portal.height / 2.0);
                if (f.length >= 15 && !f[13].equals("nan")) {
                    center = new Point(Double.parseDouble(f[13]) * portal.width / 640.0,
                                       Double.parseDouble(f[14]) * portal.height / 480.0);
                }
                out.add(new AprilTagDetection(id, 0, 50f, center, new Point[0], meta,
                        meta == null ? null : pose, new AprilTagPoseRaw(v[0], v[2], v[1]),
                        meta == null || !cameraPoseSet ? null : robotPose, SimClock.nanos()));
            }
            cache = out;
            cacheTime = Bridge.time;
            return new ArrayList<>(out);
        }

        public ArrayList<AprilTagDetection> getFreshDetections() {
            if (Bridge.time == lastTime) return null;
            lastTime = Bridge.time;
            return getDetections();
        }
    }
}
