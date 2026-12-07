package com.qualcomm.robotcore.hardware;

/**
 * 触摸传感器实现：读总线传感器槽（模拟器 touch 类型输出 0/1）。
 */
public class TouchSensorImpl implements TouchSensor {

    private final String name;
    private final int index;

    public TouchSensorImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public double getValue() {
        return MotorBus.sensorValue(index);
    }

    @Override
    public boolean isPressed() {
        return MotorBus.sensorValue(index) > 0.5;
    }

    public String getDeviceName() {
        return name;
    }
}
