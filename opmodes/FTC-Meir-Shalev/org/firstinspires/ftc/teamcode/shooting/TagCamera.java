/*
 * SUMMARY
 * The AprilTag camera, set up ONE way and used everywhere (Main Controller, Shoot 4, Tag Tuner).
 * What made tags get missed or give a wrong distance, and what this class does about each:
 *  - A tag that is not in the tag library gets no distance, so the code skipped it.
 *      -> the library holds EVERY 36h11 id (0..586) at our tag size.
 *  - Auto exposure = long, blurry frames while the robot moves -> tags not found.
 *      -> SHORT exposure, and our own auto brightness changes the gain instead (no blur,
 *         not washed out, works under any lights).
 *  - YUY2 picture format = only 10 fps at 1280x800 on our camera.
 *      -> MJPEG (the camera can do up to 120 fps).
 *  - No lens calibration for our camera -> the SDK guesses the lens -> distances off.
 *      -> we give it the lens from CAMERA_HFOV_DEG (Tag Tuner B button measures it).
 *  - Asking for a size the webcam can't do stops the camera.
 *      -> asks the webcam what it supports and picks the closest size by itself.
 *  - Camera tilted up -> the straight-line distance is longer than the floor distance.
 *      -> takes out the height difference between the tag and the lens.
 *  - Several tags in view -> it aimed at whichever came first.
 *      -> best() picks the CLOSEST wanted tag (biggest in the picture = most accurate).
 * Use: update() every loop, best(ids) = the tag to aim at, target(tag) = {distanceFt, errorDeg}
 * from the SHOOTER to the hive opening. errorDeg + = target is to the LEFT.
 * To SEE what the camera sees on a Mac: run Tag Tuner (or set LIVE_VIEW = true), connect the Mac
 * to the robot's Wi-Fi and run ./see-camera.sh from the project folder.
 */
package org.firstinspires.ftc.teamcode.shooting;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class TagCamera {
  // ---- MEASURE / TUNE ON THE ROBOT ("Tag Tuner" shows the results live) ----
  /** Width of the tag's BLACK square in inches (not the white border). 10% off = distance 10% off. */
  public static double TAG_SIZE_IN = 3.25;
  /**
   * Height of the tag CENTER minus height of the camera LENS, in inches (tag higher = +).
   * Our camera looks up at the tags, so without this the distance comes out too long.
   */
  public static double TAG_ABOVE_CAMERA_IN = 0;
  /**
   * The camera's horizontal field of view, degrees. Our camera has no calibration in the SDK,
   * so the lens is worked out from this. Distances wrong? Tag Tuner: tag exactly
   * CALIBRATE_DISTANCE_IN from the lens, press B, copy the number it shows here.
   * 0 = let the SDK use its own calibration (only for cameras it knows, like a Logitech C920).
   */
  public static double CAMERA_HFOV_DEG = 70;
  /** Tape from the camera lens to the tag CENTER when you press B in Tag Tuner, inches. */
  public static double CALIBRATE_DISTANCE_IN = 48;
  /** Tag moved to the RIGHT of the camera but the error goes + (left)? Set true. */
  public static boolean CAMERA_UPSIDE_DOWN = false;
  /** Camera lens position relative to the shooter center line, inches (right +, forward +). */
  public static double CAM_RIGHT_IN = 0, CAM_FWD_IN = 0;
  /** Hive opening relative to the tag center, inches, looking at the tag (right +, behind tag +). */
  public static double TARGET_RIGHT_IN = 0, TARGET_FWD_IN = 0;
  /** If aiming is good when square to the tag but worse at an angle, set this to -1. */
  public static double TAG_YAW_SIGN = 1;
  /** Camera size we want. If the webcam can't do it, the closest smaller size is used instead. */
  public static int CAM_WIDTH = 1280, CAM_HEIGHT = 800;
  /** MJPEG = many more frames per second (YUY2 gave only 10 fps at 1280x800). */
  public static boolean MJPEG = true;
  /** Exposure to start with (ms). Short = sharp tags even while the robot moves. */
  public static double EXPOSURE_MS = 6;
  /** Gain to start with. Auto brightness changes it; Tag Tuner shows this camera's range. */
  public static int GAIN = 50;
  /**
   * Our auto brightness: keeps the exposure short and changes the GAIN until the picture's
   * average brightness is TARGET_BRIGHTNESS (0 = black, 255 = white). Only if the gain runs
   * out does it change the exposure, never longer than MAX_AUTO_EXPOSURE_MS (= blur).
   */
  public static boolean AUTO_BRIGHTNESS = true;
  public static int TARGET_BRIGHTNESS = 100;
  public static double MAX_AUTO_EXPOSURE_MS = 12;
  /** 1 = sees small/far tags best but slow, 2 = good balance, 3 = fast but misses far tags. */
  public static int DECIMATION = 2;
  /**
   * Draw the camera picture (with the tag outlines) on the Control Hub's screen, so you can
   * watch it live on a Mac with ./see-camera.sh (scrcpy). It costs CPU: keep it false for
   * matches. Tag Tuner always turns it on.
   */
  public static boolean LIVE_VIEW = false;
  // ---------------------------------------------------------------------------

  private final VisionPortal portal; // null = no webcam in the robot configuration
  private final AprilTagProcessor tags;
  private final PictureMeter meter = new PictureMeter();
  private final ElapsedTime brightnessTimer = new ElapsedTime();
  private String sizeText = "";
  private String allSizes = "unknown"; // every size the camera can do, for Tag Tuner
  private String lensText = "";
  private boolean mjpeg = false;  // what pickSize() chose
  private int width = CAM_WIDTH;  // what pickSize() chose
  private double focalPx = 0;     // lens focal length in pixels (0 = SDK's own)
  private boolean exposureDone = false;
  private boolean autoBrightness = AUTO_BRIGHTNESS;
  // What we last sent to the camera, and what it can do (read once)
  private double exposureMs = -1, minExposureMs = 0.1, maxExposureMs = 100;
  private int gain = -1, minGain = 0, maxGain = 255;
  private boolean limitsRead = false;

  public TagCamera(HardwareMap hardwareMap) {
    this(hardwareMap, LIVE_VIEW);
  }

  /** liveView = draw the picture on the Control Hub's screen, to watch it with scrcpy. */
  public TagCamera(HardwareMap hardwareMap, boolean liveView) {
    WebcamName webcam = findWebcam(hardwareMap);
    if (webcam == null) { // keep driving without a camera instead of crashing
      portal = null;
      tags = null;
      return;
    }
    Size size = pickSize(webcam); // also decides MJPEG or YUY2
    width = size.getWidth();
    AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder()
        .setTagLibrary(library())
        .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS);
    if (CAMERA_HFOV_DEG > 0) { // pinhole lens: focal length from the field of view
      focalPx = (size.getWidth() / 2.0) / Math.tan(Math.toRadians(CAMERA_HFOV_DEG) / 2);
      tagBuilder.setLensIntrinsics(focalPx, focalPx, size.getWidth() / 2.0, size.getHeight() / 2.0);
    }
    tags = tagBuilder.build();
    tags.setDecimation(DECIMATION);
    portal = new VisionPortal.Builder()
        .setCamera(webcam)
        .addProcessors(tags, meter)
        .setCameraResolution(size)
        .setStreamFormat(mjpeg ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2)
        .enableLiveView(liveView) // off = all the CPU goes to finding tags
        .build();
  }

  /**
   * Call every loop. As soon as the camera streams it sets our short exposure, then keeps the
   * brightness right (a few times per second) if auto brightness is on.
   */
  public void update() {
    if (!exposureDone && streaming()) {
      exposureDone = setExposure(EXPOSURE_MS, GAIN);
      if (exposureDone && lensText.isEmpty()) setupFocus();
    }
    if (exposureDone && autoBrightness) adjustBrightness();
  }

  /** Camera that can focus by itself (some Logitech)? Turn it on. Most can't: twist the lens. */
  private void setupFocus() {
    FocusControl f = portal.getCameraControl(FocusControl.class);
    if (f != null && f.isModeSupported(FocusControl.Mode.ContinuousAuto)) {
      f.setMode(FocusControl.Mode.ContinuousAuto);
      lensText = "this camera focuses by itself (autofocus turned on)";
    } else {
      lensText = "fixed lens: focus it by hand (twist the lens until FOCUS is highest)";
    }
  }

  /** Can this camera focus itself, or must the lens be twisted? (empty until streaming) */
  public String lensText() {
    return lensText;
  }

  /** Gain first (no blur). Gain at its end? Then exposure, up to MAX_AUTO_EXPOSURE_MS. */
  private void adjustBrightness() {
    double b = meter.brightness;
    if (b < 0 || brightnessTimer.milliseconds() < 300) return; // let the last change show up
    brightnessTimer.reset();
    double error = TARGET_BRIGHTNESS - b; // + = too dark
    if (Math.abs(error) < 15) return;     // close enough: don't keep fiddling
    int step = (int) Math.round(error / 255.0 * (maxGain - minGain) * 0.6);
    if (step == 0) step = error > 0 ? 1 : -1;
    int newGain = gain < 0 ? gain : Math.max(minGain, Math.min(maxGain, gain + step));
    double newExposure = exposureMs;
    if (newGain == gain) { // the gain can't go further that way (or the camera has no gain)
      newExposure = exposureMs * (error > 0 ? 1.25 : 0.8);
      newExposure = Math.max(minExposureMs, Math.min(Math.min(maxExposureMs, MAX_AUTO_EXPOSURE_MS), newExposure));
    }
    if (newGain != gain || newExposure != exposureMs) setExposure(newExposure, newGain);
  }

  /** true = our auto brightness runs in update(). Tag Tuner turns it off for manual tuning. */
  public void setAutoBrightness(boolean on) {
    autoBrightness = on;
    if (on) exposureDone = false; // start again from short exposure
  }

  /** Average brightness of the picture, 0 (black) .. 255 (white), -1 = no frame yet. */
  public double brightness() {
    return meter.brightness;
  }

  /**
   * Focus meter for Tag Tuner: measures how sharp the middle of the picture is and draws it
   * BIG on the live picture, so you can twist the lens while watching ./see-camera.sh.
   */
  public void measureFocus(boolean on) {
    meter.measureFocus = on;
  }

  /** How sharp the middle of the picture is (higher = sharper), -1 = not measured. */
  public double focus() {
    return meter.focus;
  }

  /** Highest focus seen since resetBestFocus(): twist the lens back to get near it. */
  public double bestFocus() {
    return meter.bestFocus;
  }

  public void resetBestFocus() {
    meter.bestFocus = 0;
  }

  /** Every size this webcam can do, e.g. "640x400 1280x720 1280x800". */
  public String allSizes() {
    return allSizes;
  }

  public boolean streaming() {
    return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
  }

  /** Every tag in the newest frame (empty if there is no camera). */
  public List<AprilTagDetection> detections() {
    return tags == null ? new ArrayList<>() : tags.getDetections();
  }

  /** Tags from a NEW frame since the last call, or null if no new frame has arrived yet. */
  public List<AprilTagDetection> fresh() {
    return tags == null ? null : tags.getFreshDetections();
  }

  /** The closest wanted tag in the newest frame, or null. */
  public AprilTagDetection best(int[] ids) {
    return closest(detections(), ids);
  }

  /** The closest tag in the list whose id is wanted, or null. */
  public static AprilTagDetection closest(List<AprilTagDetection> list, int[] ids) {
    AprilTagDetection best = null;
    for (AprilTagDetection d : list) {
      if (d.ftcPose == null || !wanted(d.id, ids)) continue;
      if (best == null || d.ftcPose.range < best.ftcPose.range) best = d;
    }
    return best;
  }

  /** -1 entries are ignored; no real id in the list at all = every tag is wanted. */
  public static boolean wanted(int id, int[] ids) {
    boolean anyReal = false;
    for (int t : ids) {
      if (t == id) return true;
      if (t >= 0) anyReal = true;
    }
    return !anyReal;
  }

  /**
   * {distanceFt, errorDeg} from the SHOOTER to the hive opening, along the floor.
   * errorDeg + = target is to the LEFT (same sign as AutoDrive.turnDegrees). null if no tag.
   */
  public static double[] target(AprilTagDetection d) {
    if (d == null || d.ftcPose == null) return null;
    double flip = CAMERA_UPSIDE_DOWN ? -1 : 1;
    double side = flip * d.ftcPose.x;     // inches, + = tag is right of the lens
    double range = d.ftcPose.range;       // straight line, lens -> tag
    double yaw = flip * TAG_YAW_SIGN * d.ftcPose.yaw;   // radians
    // Floor distance: take out the height difference, then the sideways part = straight ahead
    double flat = range * range - TAG_ABOVE_CAMERA_IN * TAG_ABOVE_CAMERA_IN;
    double ahead = Math.sqrt(Math.max(flat - side * side, 1));
    // Hive opening in the camera frame (tag offset turned by the tag's angle), then shooter frame
    double right = side + TARGET_RIGHT_IN * Math.cos(yaw) + TARGET_FWD_IN * Math.sin(yaw) + CAM_RIGHT_IN;
    double fwd = ahead - TARGET_RIGHT_IN * Math.sin(yaw) + TARGET_FWD_IN * Math.cos(yaw) + CAM_FWD_IN;
    return new double[] {Math.hypot(right, fwd) / 12.0, Math.toDegrees(Math.atan2(-right, fwd))};
  }

  /**
   * Manual exposure (ms) + gain, kept inside what this camera can do. Only sends what changed.
   * Returns false if the camera is not streaming yet (call again later).
   */
  public boolean setExposure(double ms, int newGain) {
    if (!streaming()) return false;
    ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
    GainControl g = portal.getCameraControl(GainControl.class);
    if (exposure == null || !exposure.isModeSupported(ExposureControl.Mode.Manual)) return true;
    if (!limitsRead) { // once: what this camera can do (the settings stay in the camera
      limitsRead = true; //   between op modes, so never trust the last values)
      minExposureMs = Math.max(0.05, exposure.getMinExposure(TimeUnit.MICROSECONDS) / 1000.0);
      maxExposureMs = exposure.getMaxExposure(TimeUnit.MICROSECONDS) / 1000.0;
      if (g != null) {
        minGain = g.getMinGain();
        maxGain = g.getMaxGain();
      }
      exposureMs = -1;
      gain = -1;
    }
    if (exposure.getMode() != ExposureControl.Mode.Manual) {
      exposure.setMode(ExposureControl.Mode.Manual);
      pause(50);
      exposureMs = -1; // send both values again
      gain = -1;
    }
    ms = Math.max(minExposureMs, Math.min(maxExposureMs, ms));
    if (ms != exposureMs) {
      exposure.setExposure(Math.round(ms * 1000), TimeUnit.MICROSECONDS);
      exposureMs = ms;
      pause(20);
    }
    newGain = Math.max(minGain, Math.min(maxGain, newGain));
    if (g != null && newGain != gain) {
      g.setGain(newGain);
      gain = newGain;
    }
    return true;
  }

  /** Back to the camera's own automatic exposure (Tag Tuner uses it to compare). */
  public void setAutoExposure() {
    if (!streaming()) return;
    ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
    if (exposure == null) return;
    for (ExposureControl.Mode m : new ExposureControl.Mode[] {
        ExposureControl.Mode.AperturePriority, ExposureControl.Mode.Auto,
        ExposureControl.Mode.ContinuousAuto}) {
      if (exposure.isModeSupported(m)) {
        exposure.setMode(m);
        autoBrightness = false; // ours would switch it straight back to manual
        exposureMs = -1;        // the camera decides now
        gain = -1;
        return;
      }
    }
  }

  /** 1..4, see DECIMATION. */
  public void setDecimation(int decimation) {
    if (tags != null) tags.setDecimation(decimation);
  }

  /** e.g. "6.0 ms (camera 0.1..100), gain 50 (camera 0..255), brightness 104". */
  public String exposureText() {
    if (!streaming()) return "camera not streaming yet";
    String light = String.format("brightness %.0f (want %d)", meter.brightness, TARGET_BRIGHTNESS);
    if (exposureMs < 0) return "camera's own auto exposure, " + light;
    return String.format("%.1f ms (camera %.1f..%.0f), gain %d (camera %d..%d), %s",
        exposureMs, minExposureMs, maxExposureMs, gain, minGain, maxGain, light);
  }

  public double exposureMs() { return exposureMs; }
  public int gain() { return gain; }
  public int minGain() { return minGain; }
  public int maxGain() { return maxGain; }

  /**
   * Field of view to put in CAMERA_HFOV_DEG, from a tag that is really CALIBRATE_DISTANCE_IN
   * from the lens (straight line) but the camera says `measuredIn`. Keep the tag near the middle.
   */
  public double hfovFor(double measuredIn) {
    if (focalPx <= 0 || measuredIn <= 0) return -1;
    double trueFocal = focalPx * CALIBRATE_DISTANCE_IN / measuredIn; // distance grows with focal
    return Math.toDegrees(2 * Math.atan((width / 2.0) / trueFocal));
  }

  /** e.g. "STREAMING  1280x800  17 fps", or why there is no camera. */
  public String status() {
    if (portal == null) return "NO WEBCAM in the robot configuration (run List Hardware)";
    return String.format("%s  %s  %.0f fps", portal.getCameraState(), sizeText, portal.getFps());
  }

  /** Camera frames per second (15+ is good for detection). */
  public double fps() {
    return portal == null ? 0 : portal.getFps();
  }

  /** Ids of every tag in the newest frame, even unwanted ones, for telemetry. */
  public String idsInView() {
    StringBuilder s = new StringBuilder();
    for (AprilTagDetection d : detections()) s.append(d.id).append(' ');
    return s.length() == 0 ? "none" : s.toString();
  }

  public void close() {
    if (portal != null) portal.close();
  }

  /** Every standard tag id (36h11: 0..586) with our size, so ANY tag on the field gets a distance. */
  public static AprilTagLibrary library() {
    AprilTagLibrary.Builder b = new AprilTagLibrary.Builder();
    for (int id = 0; id <= 586; id++) b.addTag(id, "Tag " + id, TAG_SIZE_IN, DistanceUnit.INCH);
    return b.build();
  }

  /** "Webcam 1", or any webcam in the configuration if it has another name. null if none. */
  public static WebcamName findWebcam(HardwareMap hardwareMap) {
    WebcamName cam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
    if (cam == null && !hardwareMap.getAll(WebcamName.class).isEmpty()) {
      cam = hardwareMap.getAll(WebcamName.class).get(0);
    }
    return cam;
  }

  /**
   * CAM_WIDTH x CAM_HEIGHT if the webcam supports it. Otherwise the biggest supported size that
   * is not bigger, or the smallest one. Uses MJPEG if wanted and the camera has it (sets mjpeg).
   * Remembers the answer for status().
   */
  private Size pickSize(WebcamName webcam) {
    Size want = new Size(CAM_WIDTH, CAM_HEIGHT);
    CameraCharacteristics camera;
    org.firstinspires.ftc.robotcore.external.android.util.Size[] sizes = null;
    try {
      camera = webcam.getCameraCharacteristics();
      if (MJPEG) sizes = camera.getSizes(ImageFormat.JPEG);
      mjpeg = sizes != null && sizes.length > 0;
      if (!mjpeg) sizes = camera.getSizes(ImageFormat.YUY2);
    } catch (RuntimeException e) {
      camera = null;
      mjpeg = MJPEG; // can't ask the camera: just try what we want
    }
    String format = mjpeg ? "MJPEG" : "YUY2";
    if (camera == null || sizes == null || sizes.length == 0) {
      sizeText = CAM_WIDTH + "x" + CAM_HEIGHT + " " + format;
      return want;
    }
    org.firstinspires.ftc.robotcore.external.android.util.Size best = null, smallest = null;
    StringBuilder all = new StringBuilder();
    for (org.firstinspires.ftc.robotcore.external.android.util.Size s : sizes) {
      int w = s.getWidth(), h = s.getHeight();
      all.append(w).append('x').append(h).append(' ');
      boolean exact = best != null && best.getWidth() == CAM_WIDTH && best.getHeight() == CAM_HEIGHT;
      if (w == CAM_WIDTH && h == CAM_HEIGHT) best = s;
      else if (!exact && w * h <= CAM_WIDTH * CAM_HEIGHT
          && (best == null || w * h > best.getWidth() * best.getHeight())) best = s;
      if (smallest == null || w * h < smallest.getWidth() * smallest.getHeight()) smallest = s;
    }
    org.firstinspires.ftc.robotcore.external.android.util.Size use = best != null ? best : smallest;
    int maxFps = camera.getMaxFramesPerSecond(mjpeg ? ImageFormat.JPEG : ImageFormat.YUY2, use);
    boolean exact = use.getWidth() == CAM_WIDTH && use.getHeight() == CAM_HEIGHT;
    allSizes = all.toString().trim();
    sizeText = use.getWidth() + "x" + use.getHeight() + " " + format + " (camera max " + maxFps + " fps)"
        + (exact ? "" : " (wanted " + CAM_WIDTH + "x" + CAM_HEIGHT + "; camera has " + all.toString().trim() + ")");
    return new Size(use.getWidth(), use.getHeight());
  }

  private static void pause(long ms) {
    try {
      Thread.sleep(ms);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }

  /**
   * Looks at every 4th frame (cheap): average brightness (for auto brightness) and, only in
   * Tag Tuner, how sharp the middle of the picture is (for focusing the lens).
   */
  private static class PictureMeter implements VisionProcessor {
    volatile double brightness = -1;
    volatile boolean measureFocus = false;
    volatile double focus = -1, bestFocus = 0;
    private int frames = 0;
    private final Mat gray = new Mat(), blurred = new Mat(), edges = new Mat();
    private final MatOfDouble mean = new MatOfDouble(), spread = new MatOfDouble();
    private final Paint text = new Paint(), box = new Paint();
    private int width = 0, height = 0; // frame size, to draw the measured box in the right place

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
      this.width = width;
      this.height = height;
      text.setColor(Color.YELLOW);
      text.setAntiAlias(true);
      text.setTypeface(Typeface.DEFAULT_BOLD);
      box.setColor(Color.argb(170, 0, 0, 0));
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
      if (frames++ % 4 != 0) return null;
      Scalar m = Core.mean(frame);
      brightness = (m.val[0] + m.val[1] + m.val[2]) / 3;
      if (measureFocus) {
        // Middle half of the picture -> gray -> remove camera noise -> edges.
        // Sharp picture = strong edges = a big spread in the edge image.
        Mat middle = frame.submat(new Rect(frame.cols() / 4, frame.rows() / 4,
            frame.cols() / 2, frame.rows() / 2));
        Imgproc.cvtColor(middle, gray,
            frame.channels() == 4 ? Imgproc.COLOR_RGBA2GRAY : Imgproc.COLOR_RGB2GRAY);
        middle.release();
        Imgproc.GaussianBlur(gray, blurred, new org.opencv.core.Size(3, 3), 0);
        Imgproc.Laplacian(blurred, edges, CvType.CV_32F);
        Core.meanStdDev(edges, mean, spread);
        double sd = spread.toArray()[0];
        focus = sd * sd;
        bestFocus = Math.max(bestFocus, focus);
      }
      return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
        float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
      if (!measureFocus || focus < 0) return;
      // Big numbers on the live picture + a box around the measured middle part
      text.setTextSize(42 * scaleCanvasDensity);
      String line = String.format("FOCUS %.0f   best %.0f", focus, bestFocus);
      canvas.drawRect(0, 0, text.measureText(line) + 30 * scaleCanvasDensity,
          60 * scaleCanvasDensity, box);
      canvas.drawText(line, 15 * scaleCanvasDensity, 45 * scaleCanvasDensity, text);
      box.setStyle(Paint.Style.STROKE);
      box.setStrokeWidth(3 * scaleCanvasDensity);
      float s = scaleBmpPxToCanvasPx; // frame pixels -> screen
      canvas.drawRect(width / 4f * s, height / 4f * s, width * 3 / 4f * s, height * 3 / 4f * s, box);
      box.setStyle(Paint.Style.FILL);
    }
  }
}
