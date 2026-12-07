package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * FTC {@code IMU}（真实 SDK 12 的本机代码用到的子集）。
 * 真实接口还有 initialize(Parameters)/getRobotOrientation/
 * getRobotOrientationAsQuaternion/getRobotAngularVelocity（未用到，未复刻）。
 */
public interface IMU {

    YawPitchRollAngles getRobotYawPitchRollAngles();

    void resetYaw();
}
