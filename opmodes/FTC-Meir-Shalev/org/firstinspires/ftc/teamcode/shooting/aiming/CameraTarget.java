/*
 * SUMMARY
 * Reads the shooting target (an AprilTag) from the goBILDA USB camera
 * (Rolling Shutter 30 FPS or Global Shutter 100 FPS), using the FTC VisionPortal.
 *  - update():      call every loop; looks only at NEW camera frames (the same old frame must
 *                   not steer the robot again and again)
 *  - newSighting(): true on the loop a new frame saw the target; frameNanos() = when it was taken
 *  - lock(id):      only this tag from now on (-1 = any wanted tag again)
 *  - hasTarget():   true while a tag was seen in the last TAG_TIMEOUT_MS
 *  - distanceFt():  flat distance from the camera to the tag, in feet
 *  - bearingRad():  angle to the tag, positive = tag is to the LEFT (radians)
 *  - visibleIds():  every tag ID in view (to find which ID is the real target)
 * Size: asks the camera which sizes it can do and picks the closest to RESOLUTION (asking for a
 * size it can't do crashed with "Camera does not support requested resolution"). MJPEG if the
 * camera has it (more frames per second than YUY2). sizeText() shows what was picked.
 * Setup: plug the camera into a Control Hub USB port; robot configuration name "Webcam 1".
 * Focus: the lens focus is set BY HAND (turn the lens, watch the camera stream on the
 * Driver Station). Code only sets a short exposure so the image doesn't blur when moving.
 */
package org.firstinspires.ftc.teamcode.shooting.aiming;

import android.graphics.ImageFormat;
import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

public class CameraTarget {
  public static final String NAME = "Webcam 1";
  /** Tag to aim at. -1 = any tag (until the team knows the right ID). */
  public static final int TARGET_TAG_ID = -1;
  /**
   * How far the camera is tilted UP from level, degrees (robots/meir_shalev.json: pitch 37).
   * ftcPose is measured along the tilted lens, so without this the distance came out too LONG
   * up close (at a real 4 ft it read ~5.3 ft) -> it fired from too close and hit the HIVE.
   * Measure it on the real robot.
   */
  public static final double CAMERA_PITCH_DEG = 37;
  private static final double TAG_TIMEOUT_MS = 1000;
  /** Size we want. If the camera can't do it, the closest smaller size (or its smallest) is used. */
  // Our goBILDA camera can ONLY do 1280x800 (MJPEG 120 fps, YUY2 just 10 fps)
  private static final Size RESOLUTION = new Size(1280, 800);
  /** Short exposure = less motion blur. 0 = leave the camera on auto exposure. */
  private static final long EXPOSURE_MS = 6;
  private static final int GAIN = 250; // brighter image to make up for the short exposure

  private final VisionPortal portal;          // null if the camera is not in the configuration
  private final AprilTagProcessor tags;
  private final ElapsedTime sinceSeen = new ElapsedTime();
  private boolean exposureSet = false;
  private boolean hasTarget = false;
  private double distanceFt = 0;
  private double bearingRad = 0;
  private int tagId = -1;
  private int lockedId = -1;
  private boolean newSighting = false;
  private long frameNanos = 0;
  private String visibleIds = "none";
  private boolean mjpeg = false;
  private String sizeText = "no camera";

  public CameraTarget(HardwareMap hardwareMap) {
    WebcamName webcam = hardwareMap.tryGet(WebcamName.class, NAME);
    if (webcam == null) {
      portal = null;
      tags = null;
      return;
    }
    tags = new AprilTagProcessor.Builder()
        .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
        .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
        .build();
    Size size = pickSize(webcam); // also decides MJPEG or YUY2
    portal = new VisionPortal.Builder()
        .setCamera(webcam)
        .setCameraResolution(size)
        .setStreamFormat(mjpeg ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2)
        .addProcessor(tags)
        .build();
  }

  /** RESOLUTION if the camera can do it, else the biggest size not bigger, else its smallest. */
  private Size pickSize(WebcamName webcam) {
    int wantW = RESOLUTION.getWidth(), wantH = RESOLUTION.getHeight();
    CameraCharacteristics camera;
    org.firstinspires.ftc.robotcore.external.android.util.Size[] sizes;
    try {
      camera = webcam.getCameraCharacteristics();
      sizes = camera.getSizes(ImageFormat.JPEG);
      mjpeg = sizes != null && sizes.length > 0;
      if (!mjpeg) sizes = camera.getSizes(ImageFormat.YUY2);
    } catch (RuntimeException e) {
      sizeText = wantW + "x" + wantH + " YUY2 (could not ask the camera)";
      return RESOLUTION;
    }
    if (sizes == null || sizes.length == 0) {
      sizeText = wantW + "x" + wantH + " (camera lists no sizes)";
      return RESOLUTION;
    }
    org.firstinspires.ftc.robotcore.external.android.util.Size best = null, smallest = null;
    StringBuilder all = new StringBuilder();
    for (org.firstinspires.ftc.robotcore.external.android.util.Size s : sizes) {
      int w = s.getWidth(), h = s.getHeight();
      all.append(w).append('x').append(h).append(' ');
      boolean bestExact = best != null && best.getWidth() == wantW && best.getHeight() == wantH;
      if (w == wantW && h == wantH) best = s;
      else if (!bestExact && w * h <= wantW * wantH
          && (best == null || w * h > best.getWidth() * best.getHeight())) best = s;
      if (smallest == null || w * h < smallest.getWidth() * smallest.getHeight()) smallest = s;
    }
    org.firstinspires.ftc.robotcore.external.android.util.Size use = best != null ? best : smallest;
    sizeText = use.getWidth() + "x" + use.getHeight() + (mjpeg ? " MJPEG" : " YUY2")
        + " (camera has: " + all.toString().trim() + ")";
    return new Size(use.getWidth(), use.getHeight());
  }

  /** Read the newest detections. Keeps the old target for TAG_TIMEOUT_MS if a frame misses it. */
  public void update() {
    if (portal == null) {
      return;
    }
    setExposureOnce();
    newSighting = false;

    List<AprilTagDetection> detections = tags.getFreshDetections(); // null = no new frame
    if (detections == null) {
      if (sinceSeen.milliseconds() > TAG_TIMEOUT_MS) hasTarget = false;
      return;
    }
    visibleIds = detections.isEmpty() ? "none" : "";
    AprilTagDetection target = null;
    for (AprilTagDetection d : detections) {
      visibleIds += d.id + " ";
      boolean wanted = lockedId >= 0 ? d.id == lockedId
          : TARGET_TAG_ID < 0 || d.id == TARGET_TAG_ID;
      // Several wanted tags? The closest one (biggest in the picture = most accurate)
      if (wanted && d.ftcPose != null && (target == null || d.ftcPose.range < target.ftcPose.range)) {
        target = d;
      }
    }

    if (target != null) {
      // ftcPose: x = right, y = forward (inches). Flat distance ignores height.
      // Undo the camera tilt: forward along the floor = y cos(p) - z sin(p) (z = up in the lens frame)
      double p = Math.toRadians(CAMERA_PITCH_DEG);
      double ahead = target.ftcPose.y * Math.cos(p) - target.ftcPose.z * Math.sin(p);
      distanceFt = Math.hypot(target.ftcPose.x, ahead) / 12.0; // flat, along the floor
      bearingRad = Math.atan2(-target.ftcPose.x, ahead); // + = tag to the left, along the floor
      tagId = target.id;
      frameNanos = target.frameAcquisitionNanoTime;
      newSighting = true;
      hasTarget = true;
      sinceSeen.reset();
    } else if (sinceSeen.milliseconds() > TAG_TIMEOUT_MS) {
      hasTarget = false;
    }
  }

  /** Exposure can only be set once the camera is streaming. */
  private void setExposureOnce() {
    if (exposureSet || EXPOSURE_MS <= 0
        || portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
      return;
    }
    exposureSet = true; // try once only, even if this camera can't
    ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
    if (exposure == null || !exposure.isModeSupported(ExposureControl.Mode.Manual)) {
      return; // camera has no manual exposure: leave it on auto
    }
    if (exposure.getMode() != ExposureControl.Mode.Manual) {
      exposure.setMode(ExposureControl.Mode.Manual);
    }
    exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
    GainControl gain = portal.getCameraControl(GainControl.class);
    if (gain != null) gain.setGain(Math.min(GAIN, gain.getMaxGain()));
  }

  public boolean isConnected() { return portal != null; }
  /** The size and format picked, and every size the camera can do. */
  public String sizeText() { return sizeText; }
  public boolean hasTarget() { return hasTarget; }
  public double distanceFt() { return distanceFt; }
  public double bearingRad() { return bearingRad; }
  public int tagId() { return tagId; }
  public boolean newSighting() { return newSighting; }
  /** When the frame of the newest sighting was taken (System.nanoTime). */
  public long frameNanos() { return frameNanos; }
  public void lock(int id) { lockedId = id; }
  public String visibleIds() { return visibleIds; }

  public void stop() {
    if (portal != null) {
      portal.close();
    }
  }
}
