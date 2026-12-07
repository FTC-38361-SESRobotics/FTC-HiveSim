package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code CurrentUnit}（签名对齐真实 SDK 12）。电流单位枚举。
 */
public enum CurrentUnit {
    AMPS,
    MILLIAMPS;

    public double toAmps(double value) {
        return (this == AMPS) ? value : value / 1000.0;
    }

    public double toMilliAmps(double value) {
        return (this == MILLIAMPS) ? value : value * 1000.0;
    }

    /** 把 {@code value}（本单位）换算成 {@code unit} 单位。 */
    public double convert(double value, CurrentUnit unit) {
        double amps = toAmps(value);          // 先统一到安培
        return (unit == AMPS) ? amps : amps * 1000.0;
    }
}
