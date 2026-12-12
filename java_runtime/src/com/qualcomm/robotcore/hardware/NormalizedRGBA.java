package com.qualcomm.robotcore.hardware;

public class NormalizedRGBA {
    public float red, green, blue, alpha;
    public NormalizedRGBA() { }
    public NormalizedRGBA(float r, float g, float b, float a) { red = r; green = g; blue = b; alpha = a; }
    public int toColor() {
        return ((int) (Math.min(1, alpha) * 255) << 24) | ((int) (Math.min(1, red) * 255) << 16)
                | ((int) (Math.min(1, green) * 255) << 8) | (int) (Math.min(1, blue) * 255);
    }
}
