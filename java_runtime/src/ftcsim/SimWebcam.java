package ftcsim;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

public class SimWebcam implements WebcamName {
    final String name;
    public SimWebcam(String name) { this.name = name; }
    public String getDeviceName() { return name; }
    public boolean isWebcam() { return true; }
    public boolean isAttached() { return true; }
    public org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics getCameraCharacteristics() {
        return new Characteristics(Bridge.num(Bridge.call("Y", name, "fps")), Bridge.call("Y", name, "sizes"));
    }

    /** Common UVC webcam sizes; MJPEG at the camera's full frame rate, YUY2 slower at the big sizes (USB 2). */
    static class Characteristics implements org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics {
        final double fps;
        final int[][] SIZES;
        Characteristics(double fps, String sizes) {
            this.fps = fps > 0 ? fps : 30;
            String[] p = (sizes == null || sizes.isEmpty() ? "640x480" : sizes).trim().split(" ");
            SIZES = new int[p.length][];
            for (int i = 0; i < p.length; i++) {
                String[] wh = p[i].split("x");
                SIZES[i] = new int[]{Integer.parseInt(wh[0]), Integer.parseInt(wh[1])};
            }
        }
        public int[] getAndroidFormats() { return new int[]{android.graphics.ImageFormat.JPEG, android.graphics.ImageFormat.YUY2}; }
        public org.firstinspires.ftc.robotcore.external.android.util.Size[] getSizes(int format) {
            org.firstinspires.ftc.robotcore.external.android.util.Size[] out = new org.firstinspires.ftc.robotcore.external.android.util.Size[SIZES.length];
            for (int i = 0; i < SIZES.length; i++) out[i] = new org.firstinspires.ftc.robotcore.external.android.util.Size(SIZES[i][0], SIZES[i][1]);
            return out;
        }
        public org.firstinspires.ftc.robotcore.external.android.util.Size getDefaultSize(int format) {
            return new org.firstinspires.ftc.robotcore.external.android.util.Size(640, 480);
        }
        public int getMaxFramesPerSecond(int format, org.firstinspires.ftc.robotcore.external.android.util.Size s) {
            if (format == android.graphics.ImageFormat.JPEG) return (int) Math.round(fps);
            double px = (double) s.getWidth() * s.getHeight();     // uncompressed: USB 2 limits the big sizes
            return (int) Math.max(5, Math.min(fps, Math.floor(30 * 640 * 480 / px)));
        }
    }
    public String getConnectionInfo() { return "sim"; }
    public int getPortNumber() { return 0; }
    public Manufacturer getManufacturer() { return Manufacturer.Other; }
    public int getVersion() { return 1; }
    public void resetDeviceConfigurationForOpMode() { }
    public void close() { }
}
