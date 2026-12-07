package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.DcMotorImpl;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorBus;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.SharedBus;

/**
 * FTC {@code OpMode}（迭代式）的模拟基类 —— 2026-12-08 新增，
 * 让 {@code Play_LeavePark} 这类 {@code extends OpMode} 的迭代式程序
 * 也能直接在模拟器跑（此前 JavaLauncher 只收 LinearOpMode）。
 *
 * <p>字段与真实 SDK 一致：{@code hardwareMap}、{@code telemetry}、
 * {@code gamepad1/2}、{@code time}。生命周期：{@code init()} →
 * {@code init_loop()}×3 → {@code start()} → {@code loop()} 直到 AUTO 结束
 * → {@code stop()}（模拟器没有 Driver Station 按钮，固定走这个序列）。
 *
 * <p><b>时钟注意</b>：子类里 {@code System.nanoTime()} 是墙钟，
 * 不受模拟器控制；需要模拟时间请用 {@link #getRuntime()}。
 * 短阻塞脉冲（如 feedOne 的 &lt;250ms 忙等）墙钟语义与真实一致；
 * 长超时在模拟里会因步进节奏略有漂移（已知保真度缺口）。
 */
public abstract class OpMode {

    /** 由启动器注入。 */
    public SharedBus bus;

    public volatile HardwareMap hardwareMap = new HardwareMap();
    public org.firstinspires.ftc.robotcore.external.Telemetry telemetry =
        new Telemetry();
    public volatile Gamepad gamepad1 = new Gamepad();
    public volatile Gamepad gamepad2 = new Gamepad();
    public volatile double time = 0.0;

    private double startTime = 0.0;
    private boolean stopRequested = false;

    // ------------------------------------------------------------ 生命周期
    public abstract void init();

    public void init_loop() {}

    public void start() {}

    public abstract void loop();

    public void stop() {}

    // ------------------------------------------------------------ 计时
    /** 模拟时钟下的已运行秒数（与 LinearOpMode 语义一致）。 */
    public double getRuntime() {
        return bus == null ? 0.0 : bus.simTime() - startTime;
    }

    public void resetRuntime() {
        startTime = bus == null ? 0.0 : bus.simTime();
    }

    // ------------------------------------------------------------ 状态
    public void requestOpModeStop() {
        stopRequested = true;
    }

    public final void terminateOpModeNow() {
        stopRequested = true;
    }

    public boolean isStopRequested() {
        return stopRequested || !isSimActive();
    }

    protected boolean isSimActive() {
        return bus == null || bus.opmodeActive() > 0.5;
    }

    public void markStart() {
        this.startTime = bus == null ? 0.0 : bus.simTime();
    }

    // ------------------------------------------------------------ 模拟器内部
    /** 由启动器调用：注入总线与设备数。 */
    public void initForSim(SharedBus bus, int motorCount, int servoCount) {
        this.bus = bus;
        ElapsedTime.setDefaultBus(bus);
        DcMotorImpl.resetRegistry();
        MotorBus.ensure(motorCount);
        MotorBus.servo = new double[servoCount];
        MotorBus.reset();
        syncFromBus();
    }

    /** 把当前功率提交给模拟器并等它走下一步，随后同步编码器/传感器。 */
    public void stepOnce() throws InterruptedException {
        if (bus == null) return;
        DcMotorImpl.autoPilotAll();
        bus.commit(MotorBus.power, MotorBus.servo, false);
        syncFromBus();
        if (bus != null) {
            time = getRuntime();
        }
    }

    private void syncFromBus() {
        if (bus == null) return;
        int nMotor = Math.max(0, Math.min(MotorBus.power.length,
                                          bus.stateMotorCount()));
        if (MotorBus.encoder.length != MotorBus.power.length) {
            MotorBus.encoder = new double[MotorBus.power.length];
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
}
