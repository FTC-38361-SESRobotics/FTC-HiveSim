package com.qualcomm.robotcore.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import java.util.HashMap;
import java.util.Map;

/**
 * 按名字查硬件。名字与「模拟器端口」的对应来自用户填的端口配置表，
 * 由 Python 侧在启动时以 JSON 传给这里。
 *
 * <p>查不到就抛异常 —— 把「程序里写错名字」从运行时静默失败变成明确报错。
 *
 * <p>2026-12-08 起按 <b>请求的类</b> 分发设备实现（此前未知类一律盲返
 * DistanceSensorImpl，导致 get(IMU.class,...) 在调用点炸 ClassCastException）：
 * <ul>
 *   <li>DcMotor* → {@link DcMotorImpl}（同时实现 DcMotorEx，两类转型都安全）</li>
 *   <li>Servo* → {@link ServoImplEx}（含 ServoImplEx/Servo 转型）</li>
 *   <li>IMU → {@link IMUImpl}；TouchSensor → {@link TouchSensorImpl}</li>
 *   <li>GoBildaPinpointDriver → 模拟定位器（3 传感器槽）</li>
 *   <li>DistanceSensor → {@link DistanceSensorImpl}</li>
 *   <li>其余类 → 抛 IllegalArgumentException（不再静默造错类型）</li>
 * </ul>
 */
public class HardwareMap {

    /** 名字 → 模拟器端口名（如 front_left_drive=m_A1） */
    public static final Map<String, String> PORTS = new HashMap<>();

    /** 端口名 → 该端口在总线里的索引（Python 决定） */
    public static final Map<String, Integer> MOTOR_INDEX = new HashMap<>();
    public static final Map<String, Integer> SERVO_INDEX = new HashMap<>();
    public static final Map<String, Integer> SENSOR_INDEX = new HashMap<>();

    /** 端口名 → 接线反向（YAML motors.*.inverted，true = 接线反了）。 */
    public static final Map<String, Boolean> MOTOR_INVERTED = new HashMap<>();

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
        Object existing = devices.get(name);
        if (existing != null) {
            if (clazz.isInstance(existing)) {
                return (T) existing;
            }
            throw new IllegalArgumentException(
                "\"" + name + "\" 已按 "
                + existing.getClass().getSimpleName()
                + " 创建，不能再按 " + clazz.getSimpleName() + " 取");
        }
        Object dev = create(clazz, name, sim);
        devices.put(name, dev);
        return (T) dev;
    }

    private Object create(Class<?> clazz, String name, String sim) {
        String simple = clazz.getSimpleName();
        if (simple.startsWith("DcMotor")) {
            Integer idx = MOTOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是电机端口");
            }
            boolean inverted = Boolean.TRUE.equals(MOTOR_INVERTED.get(sim));
            return new DcMotorImpl(name, idx, inverted);
        }
        if (simple.startsWith("Servo")) {
            Integer idx = SERVO_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是舵机端口");
            }
            return new ServoImplEx(name, idx);
        }
        if (simple.equals("GoBildaPinpointDriver")) {
            Integer idx = SENSOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是传感器端口");
            }
            return new GoBildaPinpointDriver(name, idx);
        }
        if (simple.equals("IMU") || simple.equals("BNO055IMU")) {
            Integer idx = SENSOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是传感器端口");
            }
            return new IMUImpl(name, idx);
        }
        if (simple.equals("TouchSensor")) {
            Integer idx = SENSOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是传感器端口");
            }
            return new TouchSensorImpl(name, idx);
        }
        if (simple.equals("DistanceSensor")) {
            Integer idx = SENSOR_INDEX.get(sim);
            if (idx == null) {
                throw new IllegalArgumentException(
                    "\"" + name + "\" 映射到 " + sim + "，但它不是传感器端口");
            }
            return new DistanceSensorImpl(name, idx);
        }
        if (simple.equals("Limelight3A")) {
            Integer idx = SENSOR_INDEX.get(sim);
            return new com.qualcomm.hardware.limelightvision.Limelight3A(
                name, idx == null ? -1 : idx);
        }
        throw new IllegalArgumentException(
            "hardwareMap.get: shim 不支持的设备类型 " + clazz.getName()
            + "（受支持：DcMotor*/Servo*/IMU/TouchSensor/DistanceSensor/"
            + "GoBildaPinpointDriver）");
    }
}
