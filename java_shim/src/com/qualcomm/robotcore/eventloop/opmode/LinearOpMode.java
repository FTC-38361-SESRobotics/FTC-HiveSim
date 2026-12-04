package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorBus;
import com.qualcomm.robotcore.util.SharedBus;

/**
 * FTC {@code LinearOpMode} 的模拟实现。
 *
 * <p><b>核心约束</b>：{@link #sleep(long)} 与 {@link #getRuntime()} 必须走
 * **模拟器时钟**，不能用墙钟。原因：模拟一步 4 ms，但墙钟可能要 20 ms；
 * 若按墙钟计时，AUTO 的 30 s 会被压缩成实际 6 s 的动作，比赛完全失真。
 *
 * <p>同步方式：每 {@link #sleep(long)} 一次 = 推进模拟器若干步，
 * 直到模拟时间走过要求。程序调用 sleep 越少，模拟器步进越碎，
 * 但语义总是对的。
 */
public abstract class LinearOpMode {

    public HardwareMap hardwareMap = new HardwareMap();
    public Telemetry telemetry = new Telemetry();

    /** 由启动器注入。 */
    public SharedBus bus;

    private int motorCount;
    private int servoCount;
    private boolean stopped = false;

    public abstract void runOpMode();

    // ------------------------------------------------------------ 生命周期
    /** 由启动器调用：把端口表、总线、设备数注入进来。 */
    public void initForSim(SharedBus bus, int motorCount, int servoCount) {
        this.bus = bus;
        this.motorCount = motorCount;
        this.servoCount = servoCount;
        MotorBus.ensure(motorCount);
        MotorBus.servo = new double[servoCount];
        MotorBus.reset();
    }

    /**
     * 阻塞指定的**模拟**毫秒数。
     *
     * <p>实现：反复把当前电机功率提交给模拟器并等待下一步，
     * 直到模拟时间前进够 {@code ms}。
     */
    public void sleep(long ms) {
        if (bus == null) {
            return;                       // 未经模拟器启动（纯编译检查时）
        }
        double target = bus.simTime() + ms / 1000.0;
        try {
            while (bus.simTime() < target && isSimActive()) {
                stepOnce();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** 把当前功率提交给模拟器并等它走下一步。 */
    public void stepOnce() throws InterruptedException {
        if (bus == null) return;
        MotorBus.encoder = new double[motorCount];
        for (int i = 0; i < motorCount; i++) {
            MotorBus.encoder[i] = bus.stateMotor(i);
        }
        bus.commit(MotorBus.power, MotorBus.servo, false);
    }

    private boolean isSimActive() {
        return bus == null || bus.opmodeActive() > 0.5;
    }

    /** 模拟时钟下的已运行秒数。 */
    public double getRuntime() {
        return bus == null ? 0.0 : bus.simTime() - startTime;
    }

    private double startTime = 0.0;

    public void markStart() {
        this.startTime = bus == null ? 0.0 : bus.simTime();
    }

    /** 等待开赛（模拟器里 = 一直跑到 AUTO 开始）。 */
    public void waitForStart() {
        if (bus == null) return;
        try {
            while (bus.elapsed() <= 0.0) {
                stepOnce();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        markStart();
    }

    public boolean opModeIsActive() {
        return !stopped && isSimActive();
    }

    public boolean isStopRequested() {
        return !isSimActive();
    }

    public void requestOpModeStop() {
        stopped = true;
    }

    public void idle() {
        try {
            stepOnce();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
