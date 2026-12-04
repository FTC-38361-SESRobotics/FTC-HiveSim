package com.qualcomm.robotcore.hardware;
public interface DcMotor {
    void setPower(double p);
    double getCurrentPosition();
    void setMode(Object mode);
    void setZeroPowerBehavior(Object b);
}
