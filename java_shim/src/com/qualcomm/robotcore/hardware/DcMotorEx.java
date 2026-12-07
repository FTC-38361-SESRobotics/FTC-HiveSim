package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * FTC {@code DcMotorEx}（真实 SDK 12 的本机代码用到的子集）。
 * PID/PIDF 相关方法未复刻（本机代码未用）。
 */
public interface DcMotorEx extends DcMotor {

    void setMotorEnable();
    void setMotorDisable();
    boolean isMotorEnabled();

    void setVelocity(double angularRate);
    void setVelocity(double angularRate, AngleUnit unit);
    double getVelocity();
    double getVelocity(AngleUnit unit);

    void setTargetPositionTolerance(int tolerance);
    int getTargetPositionTolerance();

    double getCurrent(CurrentUnit unit);
    double getCurrentAlert(CurrentUnit unit);
    void setCurrentAlert(double current, CurrentUnit unit);
    boolean isOverCurrent();
}
