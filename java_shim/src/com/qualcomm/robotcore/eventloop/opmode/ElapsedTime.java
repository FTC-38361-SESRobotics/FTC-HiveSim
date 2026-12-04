package com.qualcomm.robotcore.util;

/**
 * FTC {@code ElapsedTime} 的模拟实现 —— **绑模拟时钟，不绑墙钟**。
 * 见 {@code LinearOpMode.sleep()} 的说明。
 */
public class ElapsedTime {

    private SharedBus bus;
    private double start;
    private double startElapsed;

    public ElapsedTime() {
        start = System.nanoTime() / 1e9;   // 未接模拟器时的兜底
    }

    public void attach(SharedBus bus) {
        this.bus = bus;
        reset();
    }

    public void reset() {
        if (bus != null) {
            start = bus.simTime();
            startElapsed = bus.elapsed();
        } else {
            start = System.nanoTime() / 1e9;
        }
    }

    public double seconds() {
        if (bus != null) {
            return bus.simTime() - start;
        }
        return System.nanoTime() / 1e9 - start;
    }

    public double milliseconds() {
        return seconds() * 1000.0;
    }

    /** 只看 AUTO 阶段用掉了多少秒。 */
    public double simElapsed() {
        return bus == null ? 0.0 : bus.elapsed() - startElapsed;
    }
}
