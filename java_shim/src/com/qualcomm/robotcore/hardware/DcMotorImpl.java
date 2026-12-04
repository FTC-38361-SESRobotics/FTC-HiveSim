package com.qualcomm.robotcore.hardware;

/** 电机实现：只记录功率，由 MotorBus 统一提交给模拟器。 */
public class DcMotorImpl implements DcMotor {

    private final String name;
    private final int index;
    private double power = 0.0;
    private boolean inverted = false;

    public DcMotorImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public void setPower(double p) {
        this.power = Math.max(-1.0, Math.min(1.0, p));
        MotorBus.write(index, inverted ? -this.power : this.power);
    }

    @Override
    public double getPower() {
        return power;
    }

    @Override
    public void setDirection(Direction d) {
        this.inverted = (d == Direction.REVERSE);
    }

    @Override
    public Direction getDirection() {
        return inverted ? Direction.REVERSE : Direction.FORWARD;
    }

    @Override
    public double getCurrentPosition() {
        return MotorBus.position(index);
    }

    @Override
    public void setMode(RunMode mode) { /* 模拟器不区分模式 */ }

    @Override
    public void setZeroPowerBehavior(ZeroPowerBehavior b) { /* 忽略 */ }

    @Override
    public void setTargetPosition(int p) { /* 忽略 */ }

    @Override
    public void setPowerFloat() { setPower(0.0); }

    @Override
    public String getDeviceName() { return name; }
}
