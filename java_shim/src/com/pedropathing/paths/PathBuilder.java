package com.pedropathing.paths;

import com.pedropathing.math.Pose;

/**
 * Pedro Pathing 路径构建器的模拟桩
 * （PedroDrive 只用到 {@code Paths.line(a,b).linear(a,b)} /
 * {@code Paths.curve(a,c,b).linear(a,b)} 这条链，linear 直接产出 Path）。
 */
public class PathBuilder {

    public Path linear(Pose start, Pose end) {
        return new Path();
    }
}
