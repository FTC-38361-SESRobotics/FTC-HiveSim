package com.pedropathing.api;

import com.pedropathing.math.Pose;

/** Pedro Pathing {@code PoseFactory} 的模拟桩（radians() + of()）。 */
public final class PoseFactory {

    private PoseFactory() {}

    public static PoseFactory radians() {
        return new PoseFactory();
    }

    public Pose of(double x, double y, double heading) {
        return new Pose(x, y, heading);
    }
}
