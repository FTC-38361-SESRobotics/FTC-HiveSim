package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/** 验证：sleep(1000) 必须让**模拟时间**推进 1.0 秒，而不是墙钟。 */
@Autonomous(name = "SleepTest")
public class SleepTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        waitForStart();
        lf.setPower(1.0);
        sleep(1000);                    // 模拟 1.0 s
        lf.setPower(0.0);
        System.out.println("T_AFTER_SLEEP=" + getRuntime());
    }
}
