package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code Pose3D}（签名对齐真实 SDK 12）：位置 + 姿态。
 * 本机代码（biobuzz 摄像头包装）只存取，不展开。
 */
public class Pose3D {

    protected final Position position;
    protected final YawPitchRollAngles orientation;

    public Pose3D(Position position, YawPitchRollAngles orientation) {
        this.position = position;
        this.orientation = orientation;
    }

    public Position getPosition() { return position; }
    public YawPitchRollAngles getOrientation() { return orientation; }

    @Override
    public String toString() {
        return "Pose3D(" + position + "," + orientation + ")";
    }
}
