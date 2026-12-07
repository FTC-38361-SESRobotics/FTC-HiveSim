package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * 电机实现：只记录功率，由 {@link MotorBus} 统一提交给模拟器。
 *
 * <p><b>方向语义（2026-12-08 定案）</b>——与真实 FTC 的差异必须心里有数：
 * <ul>
 *   <li>模拟器把车轮功率直接当「车头前方贡献」（总线约定 + = 车头前方）。
 *       真实车的安装镜像 / 接线补偿靠 {@code setDirection(REVERSE)}
 *       （本机代码的 DIR_*），模拟器把这层理想化了，所以
 *       <b>setDirection 不改变功率符号</b>，只影响编码器读数符号
 *       （与真实 SDK 一致：方向影响 {@code getCurrentPosition()} 的正负）。</li>
 *   <li>YAML {@code inverted: true} 才是「接线反了」的建模：
 *       功率上总线前取反（接线符号 wiringSign 与 setDirection 独立叠加）。</li>
 *   <li>结果：as-is 的 RobotBB/TeleOp（DIR_* + setDirection(REVERSE)）与
 *       SimLeavePark（方向重置）在总线上得到同一组「前进贡献」值，轨迹一致。</li>
 * </ul>
 *
 * <p><b>RUN_TO_POSITION</b>：按目标-编码器闭环自动出力，
 * 每个模拟步由 {@link #autoPilotAll()} 重新计算（编码器动了就修正方向）。
 */
public class DcMotorImpl implements DcMotorEx {

    /** 所有实例的注册表，供每步 autoPilotAll() 刷新 RUN_TO_POSITION 出力。 */
    private static final List<DcMotorImpl> INSTANCES = new ArrayList<>();

    private final String name;
    private final int index;
    private final int wiringSign;      // 接线符号：YAML inverted -> -1

    private double power = 0.0;        // 用户 setPower 的原始值（逻辑值）
    private Direction direction = Direction.FORWARD;
    private double encoderOffset = 0.0;
    private RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
    private ZeroPowerBehavior zeroPower = ZeroPowerBehavior.UNKNOWN;

    private int targetPosition = 0;
    private int targetTolerance = 2;   // 到达判定容差（ticks）
    private boolean motorEnabled = true;

    private double velocityDegPerSec = 0.0;   // setVelocity 设定（换算成等效功率）
    private double currentAlert = Double.MAX_VALUE;

    public DcMotorImpl(String name, int index, boolean inverted) {
        this.name = name;
        this.index = index;
        this.wiringSign = inverted ? -1 : 1;
        INSTANCES.add(this);
    }

    /** 兼容旧调用（不带接线符号）。 */
    public DcMotorImpl(String name, int index) {
        this(name, index, false);
    }

    // ------------------------------------------------------------ 功率/方向
    @Override
    public void setPower(double p) {
        if (Double.isNaN(p)) {
            p = 0.0;
        }
        this.power = Math.max(-1.0, Math.min(1.0, p));
        writeBus(busPowerFor(this.power));
    }

    @Override
    public double getPower() {
        return power;
    }

    @Override
    public void setDirection(Direction d) {
        this.direction = (d == null) ? Direction.FORWARD : d;
        // 只影响编码器符号，不影响功率（见类注释）
    }

    @Override
    public Direction getDirection() {
        return direction;
    }

    /** 当前状态下应该写上总线的功率。 */
    private double busPowerFor(double logicalPower) {
        if (!motorEnabled) return 0.0;
        if (mode == RunMode.RUN_TO_POSITION) {
            // 闭环：误差在「读数空间」（方向已翻转），出力要映射回物理空间。
            // reported = dirSign*(raw-offset)，raw 跟随总线功率；
            // 想让 reported 趋近 target，需要 bus = dirSign*sign(err)*|p|。
            double err = targetPosition - getCurrentPosition();
            if (Math.abs(err) <= targetTolerance) {
                return 0.0;                    // 到达：停车保持
            }
            double dirSign = (direction == Direction.REVERSE) ? -1.0 : 1.0;
            return Math.copySign(Math.abs(logicalPower), dirSign * err) * wiringSign;
        }
        // 普通模式：总线 = 接线符号 × 功率（setDirection 不参与，见类注释）
        return wiringSign * logicalPower;
    }

    private void writeBus(double busPower) {
        MotorBus.write(index, busPower);
    }

    // ------------------------------------------------------------ 编码器
    @Override
    public int getCurrentPosition() {
        double raw = MotorBus.position(index) - encoderOffset;
        double dirSign = (direction == Direction.REVERSE) ? -1.0 : 1.0;
        return (int) Math.round(dirSign * raw);
    }

    @Override
    public void setMode(RunMode mode) {
        if (mode == RunMode.STOP_AND_RESET_ENCODER) {
            encoderOffset = MotorBus.position(index);
            setPower(0.0);
        }
        this.mode = (mode == null) ? RunMode.RUN_WITHOUT_ENCODER : mode;
        writeBus(busPowerFor(power));
    }

    @Override
    public RunMode getMode() {
        return mode;
    }

    // ------------------------------------------------------------ RUN_TO_POSITION
    @Override
    public void setTargetPosition(int position) {
        this.targetPosition = position;
        writeBus(busPowerFor(power));
    }

    @Override
    public int getTargetPosition() {
        return targetPosition;
    }

    @Override
    public boolean isBusy() {
        if (mode != RunMode.RUN_TO_POSITION) {
            return false;
        }
        return Math.abs(targetPosition - getCurrentPosition()) > targetTolerance
                && Math.abs(power) > 1e-6;
    }

    @Override
    public void setTargetPositionTolerance(int tolerance) {
        this.targetTolerance = Math.max(0, tolerance);
    }

    @Override
    public int getTargetPositionTolerance() {
        return targetTolerance;
    }

    // ------------------------------------------------------------ 杂项
    @Override
    public void setZeroPowerBehavior(ZeroPowerBehavior b) {
        this.zeroPower = (b == null) ? ZeroPowerBehavior.UNKNOWN : b;
    }

    @Override
    public ZeroPowerBehavior getZeroPowerBehavior() {
        return zeroPower;
    }

    @Override
    public void setPowerFloat() {
        setPower(0.0);
    }

    @Override
    public boolean getPowerFloat() {
        return zeroPower == ZeroPowerBehavior.FLOAT;
    }

    @Override
    public String getDeviceName() {
        return name;
    }

    @Override
    public int getPortNumber() {
        return index;
    }

    // ------------------------------------------------------------ DcMotorEx
    @Override
    public void setMotorEnable() {
        motorEnabled = true;
        writeBus(busPowerFor(power));
    }

    @Override
    public void setMotorDisable() {
        motorEnabled = false;
        writeBus(0.0);
    }

    @Override
    public boolean isMotorEnabled() {
        return motorEnabled;
    }

    /** 简化：velocity 换算成等效功率（435 RPM ≈ 1.0）。 */
    private static final double MAX_RPM = 435.0;

    @Override
    public void setVelocity(double angularRate) {
        setVelocity(angularRate, AngleUnit.DEGREES);
    }

    @Override
    public void setVelocity(double angularRate, AngleUnit unit) {
        double degPerSec = unit.toDegrees(angularRate);
        this.velocityDegPerSec = degPerSec;
        double rpm = degPerSec / 6.0;               // deg/s -> rpm
        setPower(rpm / MAX_RPM);
    }

    @Override
    public double getVelocity() {
        return getVelocity(AngleUnit.DEGREES);
    }

    @Override
    public double getVelocity(AngleUnit unit) {
        double rpm = getPower() * MAX_RPM;
        double degPerSec = rpm * 6.0;
        return unit.fromDegrees(degPerSec);
    }

    @Override
    public double getCurrent(CurrentUnit unit) {
        // 估算：静止 ~0.2A，满功率 ~8A（PortProbe 用「有电流=接线正常」判据）
        double amps = 0.2 + 7.8 * Math.abs(getPower());
        return CurrentUnit.AMPS.convert(amps, unit);
    }

    @Override
    public double getCurrentAlert(CurrentUnit unit) {
        return CurrentUnit.AMPS.convert(currentAlert, unit);
    }

    @Override
    public void setCurrentAlert(double current, CurrentUnit unit) {
        this.currentAlert = unit.toAmps(current);
    }

    @Override
    public boolean isOverCurrent() {
        return Math.abs(getPower()) * 7.8 + 0.2 > currentAlert;
    }

    // ------------------------------------------------------------ 每步刷新
    /** 每个模拟步调用一次：刷新 RUN_TO_POSITION 出力。 */
    public static void autoPilotAll() {
        for (int i = 0; i < INSTANCES.size(); i++) {
            DcMotorImpl m = INSTANCES.get(i);
            if (m.mode == RunMode.RUN_TO_POSITION) {
                m.writeBus(m.busPowerFor(m.power));
            }
        }
    }

    /** OpMode 结束时清空注册表（同 JVM 多次 initForSim 会重建设备）。 */
    public static void resetRegistry() {
        INSTANCES.clear();
    }
}
