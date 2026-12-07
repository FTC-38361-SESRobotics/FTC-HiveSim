package com.qualcomm.robotcore.eventloop.opmode;

/**
 * FTC {@code LinearOpMode} 的模拟实现 —— 2026-12-08 起改为继承 {@link OpMode}
 * （与真实 SDK 的继承关系一致），字段/总线/步进都在基类里。
 *
 * <p><b>核心约束</b>：{@link #sleep(long)} 与 {@link #getRuntime()} 必须走
 * **模拟器时钟**，不能用墙钟。原因：模拟一步 4 ms，但墙钟可能要 20 ms；
 * 若按墙钟计时，AUTO 的 30 s 会被压缩成实际 6 s 的动作，比赛完全失真。
 *
 * <p>同步方式：每 {@link #sleep(long)} 一次 = 推进模拟器若干步，
 * 直到模拟时间走过要求。程序调用 sleep 越少，模拟器步进越碎，
 * 但语义总是对的。
 */
public abstract class LinearOpMode extends OpMode {

    private boolean stopped = false;
    private int sleepSeq = 0;

    public abstract void runOpMode() throws InterruptedException;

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

    @Override
    public boolean isStopRequested() {
        return stopped || super.isStopRequested();
    }

    @Override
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

    // ------------------------------------------------------------ OpMode 骨架
    // 真实 SDK 里这些是 final；这里给空实现让迭代式生命周期不影响线性程序。
    @Override public final void init() {}
    @Override public final void init_loop() {}
    @Override public final void start() {}
    @Override public final void loop() {}
    @Override public final void stop() {}
}
