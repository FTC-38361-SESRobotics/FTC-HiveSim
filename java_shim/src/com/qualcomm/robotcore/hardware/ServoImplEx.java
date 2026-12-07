package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code ServoImplEx} 最小实现：在 {@link ServoImpl} 之上补
 * PWM 开关方法（biobuzz 的 TeamActuators 用 setPwmEnable/setPwmDisable）。
 */
public class ServoImplEx extends ServoImpl {

    private boolean pwmEnabled = true;

    public ServoImplEx(String name, int index) {
        super(name, index);
    }

    public void setPwmEnable() {
        pwmEnabled = true;
    }

    public void setPwmDisable() {
        pwmEnabled = false;
    }

    public boolean isPwmEnabled() {
        return pwmEnabled;
    }
}
