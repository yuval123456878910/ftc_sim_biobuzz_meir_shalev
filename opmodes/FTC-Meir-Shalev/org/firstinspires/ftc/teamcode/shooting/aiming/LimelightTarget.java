/*
 * SUMMARY
 * Reads the shooting target (an AprilTag) from the Limelight 3A camera.
 *  - update():      call every loop; finds the target tag in the newest Limelight result
 *  - hasTarget():   true while a tag was seen in the last TAG_TIMEOUT_MS
 *  - distanceFt():  flat distance from the camera to the tag, in feet
 *  - bearingRad():  angle to the tag, positive = tag is to the LEFT (radians)
 *  - visibleIds():  every tag ID in view (to find which ID is the real target)
 * Setup: robot configuration name "limelight"; on the Limelight web page
 * (http://limelight.local:5801) pipeline 0 must be an AprilTag pipeline (36h11, correct tag size).
 * Focus / exposure are Limelight settings, not code.
 */
package org.firstinspires.ftc.teamcode.shooting.aiming;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.Collections;
import java.util.List;

public class LimelightTarget {
  public static final String NAME = "limelight";
  /** Tag to aim at. -1 = any tag (until the team knows the right ID). */
  public static final int TARGET_TAG_ID = -1;
  private static final int PIPELINE = 0;
  private static final double TAG_TIMEOUT_MS = 1000;

  private final Limelight3A limelight; // null if not in the configuration
  private final ElapsedTime sinceSeen = new ElapsedTime();
  private boolean hasTarget = false;
  private double distanceFt = 0;
  private double bearingRad = 0;
  private int tagId = -1;
  private String visibleIds = "none";

  public LimelightTarget(HardwareMap hardwareMap) {
    limelight = hardwareMap.tryGet(Limelight3A.class, NAME);
    if (limelight != null) {
      limelight.pipelineSwitch(PIPELINE);
      limelight.start();
    }
  }

  /** Read the newest Limelight result. Keeps the old target for TAG_TIMEOUT_MS if a frame misses it. */
  public void update() {
    List<LLResultTypes.FiducialResult> tags = latestTags();
    visibleIds = tags.isEmpty() ? "none" : "";
    LLResultTypes.FiducialResult target = null;
    for (LLResultTypes.FiducialResult t : tags) {
      visibleIds += t.getFiducialId() + " ";
      if (target == null && (TARGET_TAG_ID < 0 || t.getFiducialId() == TARGET_TAG_ID)) {
        target = t;
      }
    }

    if (target != null) {
      // Limelight camera space: x = right, z = forward. Flat distance ignores height.
      Position p = target.getTargetPoseCameraSpace().getPosition();
      distanceFt = p.unit.toInches(Math.hypot(p.x, p.z)) / 12.0;
      bearingRad = -Math.toRadians(target.getTargetXDegrees()); // Limelight: + = right
      tagId = target.getFiducialId();
      hasTarget = true;
      sinceSeen.reset();
    } else if (sinceSeen.milliseconds() > TAG_TIMEOUT_MS) {
      hasTarget = false;
    }
  }

  public boolean isConnected() { return limelight != null && limelight.isConnected(); }
  public boolean hasTarget() { return hasTarget; }
  public double distanceFt() { return distanceFt; }
  public double bearingRad() { return bearingRad; }
  public int tagId() { return tagId; }
  public String visibleIds() { return visibleIds; }

  public void stop() {
    if (limelight != null) {
      limelight.stop();
    }
  }

  private List<LLResultTypes.FiducialResult> latestTags() {
    LLResult result = limelight == null ? null : limelight.getLatestResult();
    if (result == null || !result.isValid()) {
      return Collections.emptyList();
    }
    return result.getFiducialResults();
  }
}
