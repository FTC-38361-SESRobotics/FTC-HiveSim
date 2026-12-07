package com.qualcomm.robotcore.eventloop.opmode;

import java.util.ArrayList;
import java.util.List;

/**
 * {@code Telemetry} 的模拟实现（接口在
 * {@link org.firstinspires.ftc.robotcore.external.Telemetry}，与真实 SDK 一致）。
 *
 * <p>默认只收集不出声；设环境变量 {@code FTC_TELEMETRY_STDOUT=1}
 * 可让 {@link #update()} 把内容打到 stdout（回归测试抓断言用）。
 */
public class Telemetry implements org.firstinspires.ftc.robotcore.external.Telemetry {

    private static final boolean ECHO =
        System.getenv("FTC_TELEMETRY_STDOUT") != null;

    private final List<String> lines = new ArrayList<>();

    @Override
    public Item addData(String k, Object v) {
        lines.add(k + " = " + v);
        return null;
    }

    @Override
    public Item addData(String k, String format, Object... args) {
        lines.add(k + " = " + String.format(format, args));
        return null;
    }

    @Override
    public Line addLine(String line) {
        lines.add(line);
        return null;
    }

    @Override
    public Line addLine() {
        lines.add("");
        return null;
    }

    @Override
    public boolean update() {
        if (ECHO) {
            for (String s : lines) {
                System.out.println("[TELEMETRY] " + s);
            }
        }
        lines.clear();
        return true;
    }

    @Override
    public void clear() {
        lines.clear();
    }
}
