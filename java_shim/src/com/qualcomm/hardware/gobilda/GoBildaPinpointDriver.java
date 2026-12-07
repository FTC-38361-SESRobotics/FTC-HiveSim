package com.qualcomm.hardware.gobilda;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import com.qualcomm.robotcore.hardware.MotorBus;

/**
 * goBILDA {@code GoBildaPinpointDriver} 的模拟实现
 * （签名对齐真实 SDK 的本机代码用到的子集）。
 *
 * <p>位姿来源：模拟器把车体的世界位姿写进传感器槽
 * （kind=pinpoint 输出 x[米] y[米] yaw[弧度] 3 个值）。
 *
 * <p><b>坐标系</b>：与真实 Pinpoint 一致 —— {@link #resetPosAndIMU()}
 * 把「当时的位姿」记为原点，之后 {@link #getPosition()} 返回
 * 相对起点的车体系位姿（x=起点车头方向为 +x，yaw 相对起点航向）。
 */
public class GoBildaPinpointDriver {

    public enum DeviceStatus {
        NOT_READY, READY, CALIBRATING,
        FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED,
        FAULT_NO_PODS_DETECTED, FAULT_IMU_RUNAWAY, FAULT_BAD_READ
    }

    private final String name;
    private final int index;          // 3 槽：x, y, yaw（世界系）

    // 起点系原点（世界系）
    private double originX = 0.0, originY = 0.0, originYaw = 0.0;
    private boolean originSet = false;

    public GoBildaPinpointDriver(String name, int index) {
        this.name = name;
        this.index = index;
    }

    /** 刷新内部缓存（真实驱动是 I2C 读；这里读共享内存，无实际动作）。 */
    public void update() {
        // 值是活的（MotorBus.sensor 每步同步），无需缓存
    }

    public DeviceStatus getDeviceStatus() {
        return DeviceStatus.READY;
    }

    /** 归零：把当前世界位姿记为起点。 */
    public void resetPosAndIMU() {
        originX = MotorBus.sensorValue(index);
        originY = MotorBus.sensorValue(index + 1);
        originYaw = MotorBus.sensorValue(index + 2);
        originSet = true;
    }

    /** 世界位姿 → 起点系车体坐标（与真实 Pinpoint 的「robot centric」一致）。 */
    private double[] relativePose() {
        double x = MotorBus.sensorValue(index);
        double y = MotorBus.sensorValue(index + 1);
        double yaw = MotorBus.sensorValue(index + 2);
        if (!originSet) {
            // 未归零：第一次 update 时自动以当前位姿为原点
            resetPosAndIMU();
            return new double[] {0.0, 0.0, 0.0};
        }
        double dx = x - originX, dy = y - originY;
        double c = Math.cos(-originYaw), s = Math.sin(-originYaw);
        double rx = c * dx - s * dy;
        double ry = s * dx + c * dy;
        double ryaw = wrap(yaw - originYaw);
        return new double[] {rx, ry, ryaw};
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public Pose2D getPosition() {
        double[] p = relativePose();
        return new Pose2D(DistanceUnit.METER, p[0], p[1],
                AngleUnit.RADIANS, p[2]);
    }

    public double getPosX(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.METER, relativePose()[0]);
    }

    public double getPosY(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.METER, relativePose()[1]);
    }

    public double getHeading(AngleUnit unit) {
        return unit.fromUnit(AngleUnit.RADIANS, relativePose()[2]);
    }

    public String getDeviceName() {
        return name;
    }
}
