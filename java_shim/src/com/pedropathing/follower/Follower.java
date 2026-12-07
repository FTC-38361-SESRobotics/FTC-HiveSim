package com.pedropathing.follower;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Pedro Pathing {@code Follower} 的模拟桩（PedroDrive 用到的子集）。
 * 桩的行为：位姿保持不变、永不 busy —— 只为让代码编译并可跑通流程。
 */
public class Follower {

    private Pose pose;

    public void setPose(Pose pose) { this.pose = pose; }

    public Pose pose() { return pose; }

    public void update() { /* 无物理可推 */ }

    public boolean isBusy() { return false; }

    public void stop() { /* 无出力可停 */ }

    public void follow(Path path) { /* 路径不执行 */ }
}
