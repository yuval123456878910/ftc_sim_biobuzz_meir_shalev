package org.firstinspires.ftc.vision.apriltag;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.LinkedHashMap;
import java.util.Map;

public class AprilTagLibrary {
    private final Map<Integer, AprilTagMetadata> tags;
    private AprilTagLibrary(Map<Integer, AprilTagMetadata> tags) { this.tags = tags; }
    public AprilTagMetadata lookupTag(int id) { return tags.get(id); }
    public AprilTagMetadata[] getAllTags() { return tags.values().toArray(new AprilTagMetadata[0]); }

    public static class Builder {
        private final Map<Integer, AprilTagMetadata> tags = new LinkedHashMap<>();
        public Builder addTag(AprilTagMetadata m) { tags.put(m.id, m); return this; }
        public Builder addTag(int id, String name, double size, DistanceUnit unit) { return addTag(new AprilTagMetadata(id, name, size, unit)); }
        public Builder addTags(AprilTagLibrary lib) { for (AprilTagMetadata m : lib.getAllTags()) addTag(m); return this; }
        public Builder setAllowOverwrite(boolean b) { return this; }
        public AprilTagLibrary build() { return new AprilTagLibrary(tags); }
    }
}
