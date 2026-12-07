package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code DcMotor}（签名对齐真实 SDK 12 的本机代码用到的子集）。
 * 关键签名：{@code int getCurrentPosition()}（不是 double！）、{@code boolean isBusy()}。
 * RunMode / ZeroPowerBehavior 与真实 SDK 一样嵌套在本接口里；
 * Direction 继承自 {@link DcMotorSimple}。
 */
public interface DcMotor extends DcMotorSimple {

    enum RunMode {
        RUN_WITHOUT_ENCODER,
        RUN_USING_ENCODER,
        RUN_TO_POSITION,
        STOP_AND_RESET_ENCODER
    }

    enum ZeroPowerBehavior { UNKNOWN, BRAKE, FLOAT }

    int getCurrentPosition();
    boolean isBusy();
    void setTargetPosition(int position);
    int getTargetPosition();
    void setMode(RunMode mode);
    RunMode getMode();
    void setZeroPowerBehavior(ZeroPowerBehavior b);
    ZeroPowerBehavior getZeroPowerBehavior();
    void setPowerFloat();
    boolean getPowerFloat();
    int getPortNumber();
}
