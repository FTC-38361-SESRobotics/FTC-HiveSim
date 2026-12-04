package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 30 秒 AUTO：A 车开到红方投篮站位 (-0.62, +1.27) 并射击。
 *
 * 路径：起点 (-1.24, -0.43)
 *   ① 原地左转 90°（朝 +y）
 *   ② 前进 1.6 m → 到 (-1.17, +1.2)
 *   ③ 原地右转 90°（朝 +x 回到初始朝向，但位置变了）
 *   ④ 前进 0.55 m → 到 (-0.62, +1.2)  ≈ 站位
 *   ⑤ 开火
 *
 * 模拟器底盘只有 vx（机身 x）驱动，所以每一步都是「先转向、再前进」。
 */
@Autonomous(name = "AutoShoot")
public class AutoShoot extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class, "rightBack");
        DcMotor shooter = hardwareMap.get(DcMotor.class, "shooter");
        ElapsedTime timer = new ElapsedTime();

        telemetry.addData("status", "ready");
        telemetry.update();
        waitForStart();
        timer.reset();

        // ① 左转 90° 朝 +y
        spin(lf, rf, lb, rb, 1.0);
        sleep(650);
        stop(lf, rf, lb, rb);
        sleep(250);

        // ② 前进到 y≈+1.05（可走通道，别贴墙：y>1.2 是障碍）
        drive(lf, rf, lb, rb, 0.5);
        sleep(1350);
        stop(lf, rf, lb, rb);
        sleep(250);

        // ③ 右转 45°：让车头斜对 HIVE（站位在车的右前上方）
        spin(lf, rf, lb, rb, -1.0);
        sleep(330);
        stop(lf, rf, lb, rb);
        sleep(300);

        // ⑤ 开火
        shooter.setPower(1.0);
        sleep(2500);
        shooter.setPower(0.0);

        while (opModeIsActive()) {
            sleep(200);
        }
        System.out.println("ELAPSED=" + timer.seconds());
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                       double p) {
        lf.setPower(p); rf.setPower(p); lb.setPower(p); rb.setPower(p);
    }

    private void stop(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        drive(lf, rf, lb, rb, 0.0);
    }

    private void spin(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                      double p) {
        lf.setPower(p); lb.setPower(p);
        rf.setPower(-p); rb.setPower(-p);
    }
}
