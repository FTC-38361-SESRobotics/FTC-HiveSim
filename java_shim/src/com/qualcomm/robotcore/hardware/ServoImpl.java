package com.qualcomm.robotcore.hardware;

/** 舵机：位置 0..1，与 FTC 一致。 */
public class ServoImpl implements Servo {

    private final String name;
    private final int index;
    private double position = 0.5;

    public ServoImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public void setPosition(double p) {
        this.position = Math.max(0.0, Math.min(1.0, p));
        if (index < MotorBus.servo.length) {
            MotorBus.servo[index] = this.position;
        }
    }

    @Override
    public double getPosition() {
        return position;
    }

    @Override
    public void setDirection(Direction d) { /* 忽略 */ }

    @Override
    public Direction getDirection() { return Direction.FORWARD; }

    @Override
    public String getDeviceName() { return name; }
}
