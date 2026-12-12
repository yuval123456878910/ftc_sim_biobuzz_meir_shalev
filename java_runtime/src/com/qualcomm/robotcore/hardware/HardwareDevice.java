package com.qualcomm.robotcore.hardware;

public interface HardwareDevice {
    enum Manufacturer { Unknown, Other, Lynx, McKynzie, HiTechnic, ModernRobotics, Adafruit, Matrix, Lego, Broadcom, ams, STMicroelectronics, Navx, DFRobot, SparkFun, Maxbotix, AndyMark, DigitalChickenLabs }
    Manufacturer getManufacturer();
    String getDeviceName();
    String getConnectionInfo();
    int getVersion();
    void resetDeviceConfigurationForOpMode();
    void close();
}
