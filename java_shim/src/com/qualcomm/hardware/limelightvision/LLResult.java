package com.qualcomm.hardware.limelightvision;

import java.util.List;

/**
 * Limelight SDK {@code LLResult} 的模拟桩（本机代码用到的子集）。
 * 模拟器没有视觉输入：永远返回「无效结果」，让上层安全走「无目标」分支。
 */
public class LLResult {

    public boolean isValid() { return false; }

    public double getTimestamp() { return 0.0; }

    public int getPipelineIndex() { return 0; }

    public long getStaleness() { return 0L; }

    public double getCaptureLatency() { return 0.0; }

    public double getParseLatency() { return 0.0; }

    public double getTargetingLatency() { return 0.0; }

    public double getTx() { return 0.0; }

    public double getTy() { return 0.0; }

    public double getTa() { return 0.0; }

    public List<LLResultTypes.FiducialResult> getFiducialResults() {
        return java.util.Collections.emptyList();
    }
}
