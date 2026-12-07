package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code DcMotorSimple}（签名对齐真实 SDK 12）。
 * {@code Direction} 枚举在真实 SDK 里就嵌套在这里，
 * {@code DcMotor.Direction} 通过接口继承照样能引用。
 */
public interface DcMotorSimple {

    enum Direction { FORWARD, REVERSE }

    void setDirection(Direction direction);
    Direction getDirection();
    void setPower(double power);
    double getPower();
    String getDeviceName();
}
