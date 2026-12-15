package org.firstinspires.ftc.robotcore.external.hardware.camera;

import org.firstinspires.ftc.robotcore.external.android.util.Size;

/** What a webcam can do: picture sizes per format (android.graphics.ImageFormat) and their top frame rate. */
public interface CameraCharacteristics {
    int[] getAndroidFormats();
    Size[] getSizes(int androidFormat);
    Size getDefaultSize(int androidFormat);
    int getMaxFramesPerSecond(int androidFormat, Size size);
}
