package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 30 秒 AUTO：A 车开到红方西侧投篮站位并射击。
 *
 * 起点 (-1.24, -0.43)，开局朝 +x。模拟器底盘只有机身前进（vx），
 * 所以每一步都是「先转向、再前进」。
 *
 * 时序按 StarterBot ready 质量（~6.7 kg）+ field_collision 重标定：
 * 北进加长、东进缩短，保证发射水平距 ≥ 0.80 m 才能解出弹道。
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
        sleep(520);
        stop(lf, rf, lb, rb);
        sleep(150);

        // ② 北进到 y≈+1.43
        drive(lf, rf, lb, rb, 0.55);
        sleep(2800);
        stop(lf, rf, lb, rb);
        sleep(150);

        // ③ 右转 90° 朝 +x
        spin(lf, rf, lb, rb, -1.0);
        sleep(520);
        stop(lf, rf, lb, rb);
        sleep(150);

        // ④ 东进到 x≈-0.58（勿贴太近，dh≥0.80）
        drive(lf, rf, lb, rb, 0.50);
        sleep(400);
        stop(lf, rf, lb, rb);
        sleep(150);

        // ⑤ 右转对准格口
        spin(lf, rf, lb, rb, -1.0);
        sleep(700);
        stop(lf, rf, lb, rb);
        sleep(250);

        // ⑥ 开火
        shooter.setPower(1.0);
        sleep(4500);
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
