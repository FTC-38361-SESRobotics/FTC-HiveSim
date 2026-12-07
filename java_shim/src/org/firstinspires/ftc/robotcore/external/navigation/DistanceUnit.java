package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code DistanceUnit}（签名对齐真实 SDK 12）。长度单位枚举，带双向换算。
 */
public enum DistanceUnit {
    METER,
    CM,
    MM,
    INCH;

    public static final double mmPerInch = 25.4;
    public static final double mPerInch = 0.0254;

    private double toMmInternal(double value) {
        switch (this) {
            case METER: return value * 1000.0;
            case CM:    return value * 10.0;
            case MM:    return value;
            default:    return value * mmPerInch;   // INCH
        }
    }

    private double fromMmInternal(double mm) {
        switch (this) {
            case METER: return mm / 1000.0;
            case CM:    return mm / 10.0;
            case MM:    return mm;
            default:    return mm / mmPerInch;      // INCH
        }
    }

    /** 把 {@code from} 单位的长度换算成本单位。 */
    public double fromUnit(DistanceUnit from, double value) {
        if (from == this) return value;
        return fromMmInternal(from.toMmInternal(value));
    }

    public double fromMeters(double meters) { return fromUnit(METER, meters); }
    public double fromInches(double inches) { return fromUnit(INCH, inches); }
    public double fromCm(double cm)         { return fromUnit(CM, cm); }
    public double fromMm(double mm)         { return fromUnit(MM, mm); }

    public double toMeters(double value) { return METER.fromUnit(this, value); }
    public double toInches(double value) { return INCH.fromUnit(this, value); }
    public double toCm(double value)     { return CM.fromUnit(this, value); }
    public double toMm(double value)     { return MM.fromUnit(this, value); }
}
