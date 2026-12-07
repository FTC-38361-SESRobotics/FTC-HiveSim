package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * IMU 实现：读总线传感器槽（模拟器 imu 类型输出 yaw/pitch/roll 3 个弧度值）。
 */
public class IMUImpl implements IMU {

    private final String name;
    private final int index;

    public IMUImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public YawPitchRollAngles getRobotYawPitchRollAngles() {
        double yaw = MotorBus.sensorValue(index);
        double pitch = MotorBus.sensorValue(index + 1);
        double roll = MotorBus.sensorValue(index + 2);
        return new YawPitchRollAngles(AngleUnit.RADIANS, yaw, pitch, roll, 0L);
    }

    @Override
    public void resetYaw() {
        // 模拟器位姿是绝对的；resetYaw 无对应物（返回读数照旧）。
    }

    public String getDeviceName() {
        return name;
    }
}
