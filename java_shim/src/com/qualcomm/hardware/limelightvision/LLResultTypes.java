package com.qualcomm.hardware.limelightvision;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

/**
 * Limelight SDK {@code LLResultTypes} 的模拟桩。
 * 只复刻本机代码用到的 {@code FiducialResult}。
 */
public class LLResultTypes {

    public static class FiducialResult {

        public int getFiducialId() { return -1; }

        public double getTargetXDegrees() { return 0.0; }

        public double getTargetYDegrees() { return 0.0; }

        public double getTargetArea() { return 0.0; }

        /** 4 个角点，每点 (x, y) 像素。 */
        public List<List<Double>> getTargetCorners() {
            return java.util.Collections.emptyList();
        }

        public Pose3D getTargetPoseCameraSpace() { return null; }
    }
}
