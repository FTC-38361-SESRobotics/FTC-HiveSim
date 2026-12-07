package com.qualcomm.robotcore.eventloop.opmode;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * FTC {@code @Autonomous} 注解。
 * 真实 SDK 12 有 name/group/preselectTeleOp 三个元素，这里对齐。
 */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.TYPE)
public @interface Autonomous {
    String name() default "";
    String group() default "";
    String preselectTeleOp() default "";
}
