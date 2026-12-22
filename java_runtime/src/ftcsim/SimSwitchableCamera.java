package ftcsim;

import org.firstinspires.ftc.robotcore.external.hardware.camera.*;

public class SimSwitchableCamera implements SwitchableCameraName {
    private final CameraName[] members;
    public SimSwitchableCamera(CameraName[] m) { members = m; }
    public CameraName[] getMembers() { return members; }
    public boolean isWebcam() { return false; }
}
