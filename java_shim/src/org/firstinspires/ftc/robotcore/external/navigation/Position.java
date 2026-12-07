package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code Position} 最小实现（只为撑起 {@link Pose3D} 签名）。
 * 真实 SDK 还有 Velocity/微分等构造，本机代码未用到。
 */
public class Position {

    protected final DistanceUnit unit;
    protected final double x, y, z;
    protected final long acquisitionTime;

    public Position(DistanceUnit unit, double x, double y, double z,
                    long acquisitionTime) {
        this.unit = unit == null ? DistanceUnit.METER : unit;
        this.x = x;
        this.y = y;
        this.z = z;
        this.acquisitionTime = acquisitionTime;
    }

    public double x(DistanceUnit u) { return u.fromUnit(unit, x); }
    public double y(DistanceUnit u) { return u.fromUnit(unit, y); }
    public double z(DistanceUnit u) { return u.fromUnit(unit, z); }
    public DistanceUnit getUnit() { return unit; }
    public long getAcquisitionTime() { return acquisitionTime; }

    @Override
    public String toString() {
        return "Position(" + x(DistanceUnit.METER) + "," + y(DistanceUnit.METER)
                + "," + z(DistanceUnit.METER) + ")";
    }
}
