package com.qualcomm.robotcore.util;

/**
 * FTC {@code Range}（签名对齐真实 SDK 12，RobotCore javap 核对）：
 * clip(double/float/int/short/byte) + scale + throwIfRangeIsInvalid。
 */
public class Range {

    private Range() {}

    public static double clip(double value, double min, double max) {
        throwIfRangeIsInvalid(min, max);
        return Math.min(Math.max(value, min), max);
    }

    public static float clip(float value, float min, float max) {
        return (float) clip((double) value, min, max);
    }

    public static int clip(int value, int min, int max) {
        throwIfRangeIsInvalid(min, max);
        return Math.min(Math.max(value, min), max);
    }

    public static short clip(short value, short min, short max) {
        return (short) clip((int) value, min, max);
    }

    public static byte clip(byte value, byte min, byte max) {
        return (byte) clip((int) value, min, max);
    }

    /** 把 x∈[a,b] 线性映射到 y∈[c,d]。 */
    public static double scale(double x, double a, double b, double c, double d) {
        if (a == b) {
            throw new IllegalArgumentException("range is zero");
        }
        double y = c + (d - c) * ((x - a) / (b - a));
        if (c < d) {
            return clip(y, c, d);
        }
        return clip(y, d, c);
    }

    public static void throwIfRangeIsInvalid(double min, double max) {
        if (min > max) {
            throw new IllegalArgumentException("min > max");
        }
    }

    public static void throwIfRangeIsInvalid(int min, int max) {
        if (min > max) {
            throw new IllegalArgumentException("min > max");
        }
    }
}
