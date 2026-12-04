package com.qualcomm.robotcore.hardware;

/** 距离传感器：值由模拟器每步写入 MotorBus.sensor。 */
public class DistanceSensorImpl implements DistanceSensor {

    private final String name;
    private final int index;

    public DistanceSensorImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public double getDistance(Object unit) {
        if (index < MotorBus.sensor.length) {
            return MotorBus.sensor[index];
        }
        return Double.MAX_VALUE;
    }

    @Override
    public String getDeviceName() { return name; }
}
