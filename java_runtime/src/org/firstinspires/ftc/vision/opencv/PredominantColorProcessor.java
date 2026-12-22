package org.firstinspires.ftc.vision.opencv;

import java.util.Arrays;
import org.firstinspires.ftc.vision.VisionProcessor;

/** Accepted so the code runs, but colors are not measured: it always reports black. */
public abstract class PredominantColorProcessor implements VisionProcessor {
    public enum Swatch { RED, ORANGE, YELLOW, GREEN, CYAN, BLUE, PURPLE, MAGENTA, BLACK, WHITE, ARTIFACT_GREEN, ARTIFACT_PURPLE }
    public static class Result {
        public final Swatch closestSwatch;
        public final int rgb;
        public final int[] RGB = {0, 0, 0}, HSV = {0, 0, 0}, YCrCb = {0, 128, 128};
        public Result(Swatch s, int rgb) { closestSwatch = s; this.rgb = rgb; }
    }
    public static class Builder {
        private Swatch[] swatches = {};
        public Builder setRoi(ImageRegion r) { return this; }
        public Builder setSwatches(Swatch... s) { swatches = s; return this; }
        public PredominantColorProcessor build() {
            Result none = new Result(Arrays.asList(swatches).contains(Swatch.BLACK) || swatches.length == 0 ? Swatch.BLACK : swatches[0], 0);
            return new PredominantColorProcessor() { public Result getAnalysis() { return none; } };
        }
    }
    public abstract Result getAnalysis();
}
