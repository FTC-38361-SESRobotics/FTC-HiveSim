package com.pedropathing.math;

/**
 * Pedro Pathing {@code Pose} 的模拟桩（PedroDrive 用到的子集：x()/y()/heading()）。
 */
public class Pose {

    private final double x, y, heading;

    public Pose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public double x() { return x; }
    public double y() { return y; }
    public double heading() { return heading; }

    @Override
    public String toString() {
        return "Pose(" + x + "," + y + "," + heading + ")";
    }
}
