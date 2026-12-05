package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 30 秒 AUTO：A 车开到红方西侧投篮站位 ≈(-0.62, +1.27) 并射击。
 *
 * 起点 (-1.24, -0.43)，开局朝 +x。模拟器底盘只有机身前进（vx），
 * 所以每一步都是「先转向、再前进」。
 *
 * 路径：
 *   ① 原地左转 90°（朝 +y）
 *   ② 北进到 y≈+1.27
 *   ③ 原地右转 90°（朝 +x）
 *   ④ 东进到 x≈-0.62（西站位）
 *   ⑤ 略右转对准格口 → 开火
 *
 * 模拟器 Java 开火有站位/朝向门禁：不到位不出球。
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
        sleep(200);

        // ② 北进到 y≈+1.27（Δy≈1.70；0.55 功率约 1.0 m/s）
        drive(lf, rf, lb, rb, 0.55);
        sleep(1750);
        stop(lf, rf, lb, rb);
        sleep(200);

        // ③ 右转 90° 朝 +x
        spin(lf, rf, lb, rb, -1.0);
        sleep(650);
        stop(lf, rf, lb, rb);
        sleep(200);

        // ④ 东进到 x≈-0.62（Δx≈0.62）
        drive(lf, rf, lb, rb, 0.50);
        sleep(700);
        stop(lf, rf, lb, rb);
        sleep(200);

        // ⑤ 右转对准格口（站位在格口北侧，目标朝向约 -63°）
        spin(lf, rf, lb, rb, -1.0);
        sleep(460);
        stop(lf, rf, lb, rb);
        sleep(300);

        // ⑥ 开火（门禁通过后才会出球；多留时间）
        shooter.setPower(1.0);
        sleep(4000);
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
