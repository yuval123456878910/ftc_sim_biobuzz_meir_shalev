package com.qualcomm.robotcore.hardware;

/** A device with a light that can be turned on and off (some color sensors). */
public interface SwitchableLight {
    void enableLight(boolean enable);
    boolean isLightOn();
}
