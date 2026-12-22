package org.firstinspires.ftc.vision.opencv;

import com.qualcomm.robotcore.util.SortOrder;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Point;
import org.opencv.core.RotatedRect;

/** Accepted so the code runs, but the simulator does not look for color blobs: getBlobs() is always empty. */
public abstract class ColorBlobLocatorProcessor implements VisionProcessor {
    public enum ContourMode { EXTERNAL_ONLY, ALL_FLATTENED_HIERARCHY }
    public enum MorphOperationType { OPENING, CLOSING }
    public enum BlobCriteria { BY_CONTOUR_AREA, BY_DENSITY, BY_ASPECT_RATIO, BY_ARC_LENGTH, BY_CIRCULARITY }
    public static class BlobFilter { public BlobFilter(BlobCriteria c, double min, double max) { } }
    public static class BlobSort { public BlobSort(BlobCriteria c, SortOrder o) { } }
    public static abstract class Blob {
        public abstract MatOfPoint getContour();
        public abstract Point[] getContourPoints();
        public abstract int getContourArea();
        public abstract double getDensity();
        public abstract double getAspectRatio();
        public abstract RotatedRect getBoxFit();
        public abstract double getArcLength();
        public abstract double getCircularity();
        public abstract Circle getCircle();
    }
    public static class Util {
        public static void filterByCriteria(BlobCriteria c, double min, double max, List<Blob> blobs) { }
        public static void filterByArea(double min, double max, List<Blob> blobs) { }
        public static void sortByCriteria(BlobCriteria c, SortOrder o, List<Blob> blobs) { }
        public static void sortByArea(SortOrder o, List<Blob> blobs) { }
    }
    public static class Builder {
        public Builder setDrawContours(boolean b) { return this; }
        public Builder setBoxFitColor(int c) { return this; }
        public Builder setCircleFitColor(int c) { return this; }
        public Builder setRoiColor(int c) { return this; }
        public Builder setContourColor(int c) { return this; }
        public Builder setTargetColorRange(ColorRange r) { return this; }
        public Builder setContourMode(ContourMode m) { return this; }
        public Builder setRoi(ImageRegion r) { return this; }
        public Builder setBlurSize(int s) { return this; }
        public Builder setErodeSize(int s) { return this; }
        public Builder setDilateSize(int s) { return this; }
        public Builder setMorphOperationType(MorphOperationType t) { return this; }
        public ColorBlobLocatorProcessor build() {
            return new ColorBlobLocatorProcessor() {
                public void addFilter(BlobFilter f) { }
                public void removeFilter(BlobFilter f) { }
                public void removeAllFilters() { }
                public void setSort(BlobSort s) { }
                public List<Blob> getBlobs() { return new ArrayList<>(); }
            };
        }
    }
    public abstract void addFilter(BlobFilter f);
    public abstract void removeFilter(BlobFilter f);
    public abstract void removeAllFilters();
    public abstract void setSort(BlobSort s);
    public abstract List<Blob> getBlobs();
}
