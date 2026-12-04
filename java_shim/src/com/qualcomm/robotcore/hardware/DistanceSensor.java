package com.qualcomm.robotcore.hardware;

public interface DistanceSensor {
    double getDistance(Object unit);
    String getDeviceName();
}
