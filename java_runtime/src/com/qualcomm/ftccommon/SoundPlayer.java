package com.qualcomm.ftccommon;

import android.content.Context;
import java.io.File;

/** Driver Station sounds: accepted, silent. */
public class SoundPlayer {
    public static class PlaySoundParams {
        public float volume = 1, rate = 1;
        public int loopControl = 0;
        public boolean waitForNonLoopingSoundsToFinish = true;
        public PlaySoundParams() { }
        public PlaySoundParams(boolean wait) { waitForNonLoopingSoundsToFinish = wait; }
    }
    private static final SoundPlayer ONE = new SoundPlayer();
    public static SoundPlayer getInstance() { return ONE; }
    public boolean preload(Context c, int id) { return true; }
    public boolean preload(Context c, File f) { return true; }
    public void startPlaying(Context c, int id) { }
    public void startPlaying(Context c, File f) { }
    public void startPlaying(Context c, int id, PlaySoundParams p, org.firstinspires.ftc.robotcore.external.Consumer<Integer> started, Runnable finished) { if (finished != null) finished.run(); }
    public void stopPlayingAll() { }
    public void stopPlayingLoops() { }
    public void setMasterVolume(float v) { }
}
