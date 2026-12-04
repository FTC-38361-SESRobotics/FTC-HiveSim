package com.qualcomm.robotcore.hardware;

public interface DcMotor {
    enum Direction { FORWARD, REVERSE }
    enum RunMode { RUN_WITHOUT_ENCODER, RUN_USING_ENCODER, RUN_TO_POSITION, STOP_AND_RESET_ENCODER }
    enum ZeroPowerBehavior { UNKNOWN, BRAKE, FLOAT }

    void setPower(double power);
    double getPower();
    void setDirection(Direction d);
    Direction getDirection();
    double getCurrentPosition();
    void setMode(RunMode mode);
    void setZeroPowerBehavior(ZeroPowerBehavior b);
    void setTargetPosition(int position);
    void setPowerFloat();
    String getDeviceName();
}
