package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code Servo}（签名对齐真实 SDK 12 的本机代码用到的子集）。
 */
public interface Servo {

    double MIN_POSITION = 0.0;
    double MAX_POSITION = 1.0;

    enum Direction { FORWARD, REVERSE }

    void setPosition(double position);
    double getPosition();
    void setDirection(Direction d);
    Direction getDirection();
    void scaleRange(double min, double max);
    String getDeviceName();
}
