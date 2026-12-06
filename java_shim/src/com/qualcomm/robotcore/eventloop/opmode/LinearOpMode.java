package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorBus;
import com.qualcomm.robotcore.util.ElapsedTime;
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
    private int sleepSeq = 0;

    public abstract void runOpMode();

    // ------------------------------------------------------------ 生命周期
    /** 由启动器调用：把端口表、总线、设备数注入进来。 */
    public void initForSim(SharedBus bus, int motorCount, int servoCount) {
        this.bus = bus;
        this.motorCount = motorCount;
        this.servoCount = servoCount;
        ElapsedTime.setDefaultBus(bus);
        MotorBus.ensure(motorCount);
        MotorBus.servo = new double[servoCount];
        MotorBus.reset();
        syncFromBus();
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
        // 用**整数步数**而不是浮点时间比较：
        // simTime 每步累加 0.004，浮点误差会让 sleep(650) 有时走 163 步、
        // 有时走 164 步 —— 同一程序在不同机器负载下跑出不同轨迹
        // （2026-12-05 实测：moved 在 1.445 / 1.4595 之间抖）。
        // 控制周期固定 4 ms，所以步数 = ceil(ms / 4)。
        double stepMs = Math.max(0.001, bus.stepMs());
        int steps = (int) Math.ceil(ms / stepMs - 1e-9);
        if (System.getenv("FTC_STEP_DEBUG") != null) {
            sleepSeq++;
            System.err.println("[SLEEP#" + sleepSeq + "] ms=" + ms
                + " steps=" + steps + " t0=" + bus.simTime());
        }
        try {
            for (int i = 0; i < steps && opModeIsActive(); i++) {
                stepOnce();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private void syncFromBus() {
        if (bus == null) return;
        int nMotor = Math.max(0, Math.min(motorCount, bus.stateMotorCount()));
        if (MotorBus.encoder.length != motorCount) {
            MotorBus.encoder = new double[motorCount];
        }
        for (int i = 0; i < nMotor; i++) {
            MotorBus.encoder[i] = bus.stateMotor(i);
        }
        int nSensor = Math.max(0, bus.stateSensorCount());
        if (MotorBus.sensor.length != nSensor) {
            MotorBus.sensor = new double[nSensor];
        }
        for (int i = 0; i < nSensor; i++) {
            MotorBus.sensor[i] = bus.stateSensor(i);
        }
    }

    /** 把当前功率提交给模拟器并等它走下一步，随后同步最新编码器与传感器读数。 */
    public void stepOnce() throws InterruptedException {
        if (bus == null) return;
        bus.commit(MotorBus.power, MotorBus.servo, false);
        syncFromBus();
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
        // **waitForStart 不做任何步进**。模拟器从 t=0 就开始跑 AUTO，
        // Java 子进程启动有早晚；只要这里步进，启动慢的那次就会多走
        // 一两步，之后所有 seq 与模拟时间整体错位 ——
        // 同一程序跑出不同轨迹（2026-12-05 实测：t0 分别 11.0292 / 11.0250，
        // 差整整一个物理步，最终位置在 -1.43~-1.25 之间漂）。
        // 真实 FTC 里 waitForStart 也只是等，不产生硬件指令，语义一致。
        markStart();
    }

    public boolean opModeIsActive() {
        return !stopped && isSimActive();
    }

    public boolean isStopRequested() {
        return stopped || !isSimActive();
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
