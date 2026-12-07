package org.firstinspires.ftc.robotcore.external;

/**
 * FTC {@code Telemetry} 接口（真实 SDK 12 就在本包）。
 * 本机代码只用到 addData/addLine/update，Item/Line 只留类型占位
 * （真实 SDK 的链式 setFormat 等未复刻）。
 */
public interface Telemetry {

    interface Item {}
    interface Line {}

    Item addData(String caption, Object value);
    Item addData(String caption, String format, Object... args);
    Line addLine(String line);
    Line addLine();
    boolean update();
    void clear();
}
