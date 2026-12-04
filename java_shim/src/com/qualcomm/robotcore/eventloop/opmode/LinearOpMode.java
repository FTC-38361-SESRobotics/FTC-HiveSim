package com.qualcomm.robotcore.eventloop.opmode;
import com.qualcomm.robotcore.hardware.HardwareMap;
public abstract class LinearOpMode {
    public HardwareMap hardwareMap = new HardwareMap();
    public Telemetry telemetry = new Telemetry();
    public abstract void runOpMode();
    public void sleep(long ms) {}
    public void waitForStart() {}
    public boolean opModeIsActive() { return true; }
}
