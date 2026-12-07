package com.pedropathing.api;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.PathBuilder;

/** Pedro Pathing {@code Paths} 的模拟桩（line/curve）。 */
public final class Paths {

    private Paths() {}

    public static PathBuilder line(Pose start, Pose end) {
        return new PathBuilder();
    }

    public static PathBuilder curve(Pose start, Pose control, Pose end) {
        return new PathBuilder();
    }
}
