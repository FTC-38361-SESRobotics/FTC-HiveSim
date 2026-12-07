package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code AngleUnit}（签名对齐真实 SDK 12，RobotCore-12.0.0 javap 核对）。
 * 角度单位枚举：度 / 弧度，带双向换算。
 */
public enum AngleUnit {
    DEGREES,
    RADIANS;

    /** 把 {@code from} 单位的角度换算成本单位。 */
    public double fromUnit(AngleUnit from, double angle) {
        if (from == this) return angle;
        return (this == DEGREES) ? Math.toDegrees(angle) : Math.toRadians(angle);
    }

    public float fromUnit(AngleUnit from, float angle) {
        return (float) fromUnit(from, (double) angle);
    }

    public double fromDegrees(double degrees) {
        return fromUnit(DEGREES, degrees);
    }

    public float fromDegrees(float degrees) {
        return fromUnit(DEGREES, degrees);
    }

    public double fromRadians(double radians) {
        return fromUnit(RADIANS, radians);
    }

    public float fromRadians(float radians) {
        return fromUnit(RADIANS, radians);
    }

    public double toDegrees(double angle) {
        return fromUnit(DEGREES, angle);
    }

    public float toDegrees(float angle) {
        return fromUnit(DEGREES, angle);
    }

    public double toRadians(double angle) {
        return fromUnit(RADIANS, angle);
    }

    public float toRadians(float angle) {
        return fromUnit(RADIANS, angle);
    }
}
