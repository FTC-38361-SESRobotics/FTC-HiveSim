package com.qualcomm.robotcore.hardware;

import java.util.HashMap;
import java.util.Map;

/**
 * 按名字查硬件。名字与「模拟器端口」的对应来自用户填的端口配置表，
 * 由 Python 侧在启动时以文本形式传给这里（每行 {@code 名字=sim端口}）。
 *
 * <p>查不到就抛异常 —— 对应设计文档 §5 第 5 条：
 * 把「程序里写错名字」从运行时静默失败变成明确报错。
 */
public class HardwareMap {

    /** 名字 → 模拟器端口名（如 leftFront=m_A0） */
    public static final Map<String, String> PORTS = new HashMap<>();

    /** 端口名 → 该端口在总线里的索引（Python 决定，按名字字典序排好） */
    public static final Map<String, Integer> MOTOR_INDEX = new HashMap<>();
    public static final Map<String, Integer> SERVO_INDEX = new HashMap<>();
    public static final Map<String, Integer> SENSOR_INDEX = new HashMap<>();

    /** 同名设备复用同一实例，避免重复 get() 导致反转/功率状态分裂。 */
    private final Map<String, Object> devices = new HashMap<>();

    @SuppressWarnings("unchecked")
    public <T> T get(Class<? extends T> clazz, String name) {
        String sim = PORTS.get(name);
        if (sim == null) {
            throw new IllegalArgumentException(
                "hardwareMap.get: 端口配置表里没有 \"" + name + "\"\n"
                + "  可用名字：" + PORTS.keySet());
        }
        String simple = clazz.getSimpleName();
        String cacheKey = simple + ":" + name;
        Object existing = devices.get(cacheKey);
        if (existing != null) {
            return (T) existing;
        }
        Object dev;
        if (simple.startsWith("DcMotor")) {
            Integer idx = MOTOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是电机端口");
            }
            dev = new DcMotorImpl(name, idx);
        } else if (simple.startsWith("Servo")) {
            Integer idx = SERVO_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是舵机端口");
            }
            dev = new ServoImpl(name, idx);
        } else {
            Integer idx = SENSOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是传感器端口");
            }
            dev = new DistanceSensorImpl(name, idx);
        }
        devices.put(cacheKey, dev);
        return (T) dev;
    }
}
