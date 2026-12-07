package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code TouchSensor}（签名对齐真实 SDK 12）。
 */
public interface TouchSensor {
    double getValue();
    boolean isPressed();
}
