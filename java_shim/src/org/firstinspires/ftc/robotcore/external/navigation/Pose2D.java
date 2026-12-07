package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * FTC {@code Pose2D}（签名对齐真实 SDK 12）。
 * 真实构造器：{@code Pose2D(DistanceUnit, x, y, AngleUnit, heading)}，
 * getX/getY/getHeading 按请求单位换算。
 */
public class Pose2D {

    protected final double x;
    protected final double y;
    protected final DistanceUnit distanceUnit;
    protected final double heading;
    protected final AngleUnit headingUnit;

    public Pose2D(DistanceUnit distanceUnit, double x, double y,
                  AngleUnit headingUnit, double heading) {
        this.distanceUnit = distanceUnit == null ? DistanceUnit.METER : distanceUnit;
        this.headingUnit = headingUnit == null ? AngleUnit.RADIANS : headingUnit;
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public double getX(DistanceUnit unit) { return unit.fromUnit(distanceUnit, x); }
    public double getY(DistanceUnit unit) { return unit.fromUnit(distanceUnit, y); }
    public double getHeading(AngleUnit unit) { return unit.fromUnit(headingUnit, heading); }

    @Override
    public String toString() {
        return "Pose2D(" + getX(DistanceUnit.METER) + "m," + getY(DistanceUnit.METER)
                + "m," + getHeading(AngleUnit.DEGREES) + "deg)";
    }
}
