package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code YawPitchRollAngles}（签名对齐真实 SDK 12）。
 * 真实构造器：{@code YawPitchRollAngles(AngleUnit, yaw, pitch, roll, acquisitionTime)}。
 */
public class YawPitchRollAngles {

    private final AngleUnit unit;
    private final double yaw, pitch, roll;
    private final long acquisitionTime;

    public YawPitchRollAngles(AngleUnit unit, double yaw, double pitch,
                              double roll, long acquisitionTime) {
        this.unit = unit == null ? AngleUnit.DEGREES : unit;
        this.yaw = yaw;
        this.pitch = pitch;
        this.roll = roll;
        this.acquisitionTime = acquisitionTime;
    }

    public double getYaw() { return yaw; }
    public double getYaw(AngleUnit u) { return u.fromUnit(unit, yaw); }

    public double getPitch() { return pitch; }
    public double getPitch(AngleUnit u) { return u.fromUnit(unit, pitch); }

    public double getRoll() { return roll; }
    public double getRoll(AngleUnit u) { return u.fromUnit(unit, roll); }

    public long getAcquisitionTime() { return acquisitionTime; }

    @Override
    public String toString() {
        return "YawPitchRollAngles(" + getYaw(AngleUnit.DEGREES) + ","
                + getPitch(AngleUnit.DEGREES) + "," + getRoll(AngleUnit.DEGREES) + ")";
    }
}
