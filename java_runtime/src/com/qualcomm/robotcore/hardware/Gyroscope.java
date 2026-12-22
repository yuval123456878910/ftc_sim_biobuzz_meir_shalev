package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;

public interface Gyroscope {
    AngularVelocity getAngularVelocity(AngleUnit unit);
}
