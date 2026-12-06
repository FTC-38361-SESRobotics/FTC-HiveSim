package com.qualcomm.robotcore.hardware;

/** 电机实现：只记录功率，由 MotorBus 统一提交给模拟器。 */
public class DcMotorImpl implements DcMotor {

    private final String name;
    private final int index;
    private double power = 0.0;
    private boolean inverted = false;
    private double encoderOffset = 0.0;

    public DcMotorImpl(String name, int index) {
        this.name = name;
        this.index = index;
    }

    @Override
    public void setPower(double p) {
        if (Double.isNaN(p)) {
            p = 0.0;
        }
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
        MotorBus.write(index, inverted ? -this.power : this.power);
    }

    @Override
    public Direction getDirection() {
        return inverted ? Direction.REVERSE : Direction.FORWARD;
    }

    @Override
    public double getCurrentPosition() {
        double raw = MotorBus.position(index) - encoderOffset;
        return inverted ? -raw : raw;
    }

    @Override
    public void setMode(RunMode mode) {
        if (mode == RunMode.STOP_AND_RESET_ENCODER) {
            encoderOffset = MotorBus.position(index);
            setPower(0.0);
        }
    }

    @Override
    public void setZeroPowerBehavior(ZeroPowerBehavior b) { /* 忽略 */ }

    @Override
    public void setTargetPosition(int p) { /* 忽略 */ }

    @Override
    public void setPowerFloat() { setPower(0.0); }

    @Override
    public String getDeviceName() { return name; }
}
