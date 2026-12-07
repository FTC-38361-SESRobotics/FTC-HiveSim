package com.qualcomm.robotcore.hardware;

/**
 * FTC {@code Gamepad} 的字段级对齐（真实 SDK 12：com.qualcomm.robotcore.hardware.Gamepad）。
 * 全部 public volatile 字段与真实类同名同类型；方法只保留常用的
 * reset/copy/atRest（LED/震动队列等真实内部件未复刻）。
 *
 * <p>模拟器默认不喂手柄输入（字段恒为松开/0）；如需脚本化输入，
 * {@code JavaLauncher} 支持 {@code FTC_GAMEPAD_JSON} 环境变量按模拟时钟注入。
 */
public class Gamepad {

    public volatile float left_stick_x;
    public volatile float left_stick_y;
    public volatile float right_stick_x;
    public volatile float right_stick_y;

    public volatile boolean dpad_up;
    public volatile boolean dpad_down;
    public volatile boolean dpad_left;
    public volatile boolean dpad_right;

    public volatile boolean a;
    public volatile boolean b;
    public volatile boolean x;
    public volatile boolean y;

    public volatile boolean guide;
    public volatile boolean start;
    public volatile boolean back;

    public volatile boolean left_bumper;
    public volatile boolean right_bumper;
    public volatile boolean left_stick_button;
    public volatile boolean right_stick_button;

    public volatile float left_trigger;
    public volatile float right_trigger;
    public volatile boolean left_trigger_pressed;
    public volatile boolean right_trigger_pressed;

    // PS 手柄别名（真实 SDK 同样暴露）
    public volatile boolean circle;
    public volatile boolean cross;
    public volatile boolean triangle;
    public volatile boolean square;
    public volatile boolean share;
    public volatile boolean options;
    public volatile boolean touchpad;
    public volatile boolean ps;

    public Gamepad() {}

    /** 全部归零（松开）。 */
    public void reset() {
        left_stick_x = left_stick_y = right_stick_x = right_stick_y = 0f;
        left_trigger = right_trigger = 0f;
        dpad_up = dpad_down = dpad_left = dpad_right = false;
        a = b = x = y = false;
        guide = start = back = false;
        left_bumper = right_bumper = false;
        left_stick_button = right_stick_button = false;
        left_trigger_pressed = right_trigger_pressed = false;
        circle = cross = triangle = square = false;
        share = options = touchpad = ps = false;
    }

    /** 把 other 的状态拷贝到本对象。 */
    public void copy(Gamepad other) {
        if (other == null) return;
        this.left_stick_x = other.left_stick_x;
        this.left_stick_y = other.left_stick_y;
        this.right_stick_x = other.right_stick_x;
        this.right_stick_y = other.right_stick_y;
        this.left_trigger = other.left_trigger;
        this.right_trigger = other.right_trigger;
        this.dpad_up = other.dpad_up;
        this.dpad_down = other.dpad_down;
        this.dpad_left = other.dpad_left;
        this.dpad_right = other.dpad_right;
        this.a = other.a;
        this.b = other.b;
        this.x = other.x;
        this.y = other.y;
        this.guide = other.guide;
        this.start = other.start;
        this.back = other.back;
        this.left_bumper = other.left_bumper;
        this.right_bumper = other.right_bumper;
        this.left_stick_button = other.left_stick_button;
        this.right_stick_button = other.right_stick_button;
        this.left_trigger_pressed = other.left_trigger_pressed;
        this.right_trigger_pressed = other.right_trigger_pressed;
        this.circle = other.circle;
        this.cross = other.cross;
        this.triangle = other.triangle;
        this.square = other.square;
        this.share = other.share;
        this.options = other.options;
        this.touchpad = other.touchpad;
        this.ps = other.ps;
    }

    /** 没有任何输入 = true。 */
    public boolean atRest() {
        return left_stick_x == 0f && left_stick_y == 0f
                && right_stick_x == 0f && right_stick_y == 0f
                && left_trigger == 0f && right_trigger == 0f
                && !dpad_up && !dpad_down && !dpad_left && !dpad_right
                && !a && !b && !x && !y
                && !guide && !start && !back
                && !left_bumper && !right_bumper
                && !left_stick_button && !right_stick_button
                && !circle && !cross && !triangle && !square
                && !share && !options && !touchpad && !ps;
    }
}
