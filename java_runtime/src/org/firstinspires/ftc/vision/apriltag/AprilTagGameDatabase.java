package org.firstinspires.ftc.vision.apriltag;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** BIOBUZZ hive cell tags (IDs 30-45). */
public class AprilTagGameDatabase {
    public static AprilTagLibrary getCurrentGameTagLibrary() {
        AprilTagLibrary.Builder b = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) b.addTag(id, "BIOBUZZ Cell Tag " + id, 3.25, DistanceUnit.INCH);
        return b.build();
    }
    public static AprilTagLibrary getSampleTagLibrary() { return getCurrentGameTagLibrary(); }
}
