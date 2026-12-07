package com.qualcomm.robotcore.hardware;

/**
 * 所有电机的当前功率都攒在这里，由 {@code LinearOpMode.commitToSim()}
 * 统一步进一次，避免同一控制周期内多次写总线。
 */
public final class MotorBus {

    public static double[] power = new double[0];
    public static double[] servo = new double[0];
    public static double[] encoder = new double[0];
    public static double[] sensor = new double[0];

    private MotorBus() {}

    public static void ensure(int n) {
        if (power.length != n) {
            power = new double[n];
            encoder = new double[n];
        }
    }

    public static void write(int index, double p) {
        if (index >= 0 && index < power.length) {
            power[index] = p;
        }
    }

    public static double position(int index) {
        return (index >= 0 && index < encoder.length) ? encoder[index] : 0.0;
    }

    /** 传感器槽读数（越界返回 0）。 */
    public static double sensorValue(int index) {
        return (index >= 0 && index < sensor.length) ? sensor[index] : 0.0;
    }

    public static void reset() {
        for (int i = 0; i < power.length; i++) power[i] = 0.0;
        for (int i = 0; i < servo.length; i++) servo[i] = 0.0;
    }
}
