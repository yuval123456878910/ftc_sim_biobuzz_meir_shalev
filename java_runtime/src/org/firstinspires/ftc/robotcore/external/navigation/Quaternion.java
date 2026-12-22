package org.firstinspires.ftc.robotcore.external.navigation;

/** A rotation as 4 numbers, with the same fields as the FTC SDK's class. */
public class Quaternion {
    public float w, x, y, z;
    public long acquisitionTime;
    public Quaternion() { this(1, 0, 0, 0, 0); }
    public Quaternion(float w, float x, float y, float z, long acquisitionTime) {
        this.w = w; this.x = x; this.y = y; this.z = z; this.acquisitionTime = acquisitionTime;
    }
    public static Quaternion identityQuaternion() { return new Quaternion(); }
    public float magnitude() { return (float) Math.sqrt(w * w + x * x + y * y + z * z); }
    public Quaternion normalized() {
        float m = magnitude();
        return new Quaternion(w / m, x / m, y / m, z / m, acquisitionTime);
    }
    public Quaternion conjugate() { return new Quaternion(w, -x, -y, -z, acquisitionTime); }
    public Quaternion inverse() { return normalized().conjugate(); }
    public Quaternion multiply(Quaternion q, long acquisitionTime) {
        return new Quaternion(
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w, acquisitionTime);
    }
    @Override public String toString() { return String.format("{w=%.3f, x=%.3f, y=%.3f, z=%.3f}", w, x, y, z); }
}
