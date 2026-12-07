package com.qualcomm.hardware.limelightvision;

/**
 * Limelight {@code Limelight3A} 的模拟桩（本机代码用到的子集）。
 * 模拟器没有摄像头：连接/运行状态固定，结果永远「无效」。
 */
public class Limelight3A {

    private final String name;
    private boolean running = false;
    private int pipeline = 0;

    public Limelight3A(String name, int index) {
        this.name = name;
    }

    public void start() { running = true; }

    public void stop() { running = false; }

    public void setPollRateHz(double hz) { /* 无实际轮询 */ }

    public void reloadPipeline() { /* 无管线可重载 */ }

    public void pipelineSwitch(int index) { this.pipeline = index; }

    public boolean isConnected() { return true; }

    public boolean isRunning() { return running; }

    public LLStatus getStatus() { return new LLStatus(); }

    /** 永远返回无效结果（无视觉输入），上层走「无目标」分支。 */
    public LLResult getLatestResult() { return new LLResult(); }

    public String getDeviceName() { return name; }
}
