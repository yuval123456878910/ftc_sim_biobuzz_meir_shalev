package com.qualcomm.robotcore.util;

public interface WebHandlerManager {
    void register(String command, WebHandler webHandler);
    WebHandler getRegistered(String command);
}
