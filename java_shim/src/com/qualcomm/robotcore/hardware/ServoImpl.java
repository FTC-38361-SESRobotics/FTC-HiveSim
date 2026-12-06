package com.qualcomm.robotcore.hardware;

/** 舵机：位置 0..1，与 FTC 一致。 */
public class ServoImpl implements Servo {

    private final String name;
    private final int index;
    private double position = 0.5;
    private Direction direction = Direction.FORWARD;

    public ServoImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public void setPosition(double p) {
        if (Double.isNaN(p)) {
            p = 0.5;
        }
        this.position = Math.max(0.0, Math.min(1.0, p));
        double out = (direction == Direction.REVERSE) ? (1.0 - this.position) : this.position;
        if (index >= 0 && index < MotorBus.servo.length) {
            MotorBus.servo[index] = out;
        }
    }

    @Override
    public double getPosition() {
        return position;
    }

    @Override
    public void setDirection(Direction d) {
        if (d != null) {
            this.direction = d;
        }
    }

    @Override
    public Direction getDirection() { return direction; }

    @Override
    public String getDeviceName() { return name; }
}
