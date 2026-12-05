package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 双车齐射 AUTO（分走廊，避免互撞）。
 *
 * 配套：{@code examples/java/robot_config_AB.yaml}
 *
 * 起点：A (-1.24, -0.43)、B (-1.24, -1.29)，开局朝 +x。
 * 站位：西 s0≈(-0.62, +1.27)、东 s1≈(-0.02, +1.27)。
 *
 * 策略：
 *   B 先沿南走廊东撤到场外（给 A 让出西侧通道，避免车-车顶死）
 *   A 按 AutoShoot 路径上西站位并对准
 *   B 再左转北进东站位并对准
 *   双车开火（门禁：不到站/朝向不对不出球）
 */
@Autonomous(name = "DualShoot")
public class DualShoot extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor lfA = hardwareMap.get(DcMotor.class, "leftFrontA");
        DcMotor rfA = hardwareMap.get(DcMotor.class, "rightFrontA");
        DcMotor lbA = hardwareMap.get(DcMotor.class, "leftBackA");
        DcMotor rbA = hardwareMap.get(DcMotor.class, "rightBackA");
        DcMotor shA = hardwareMap.get(DcMotor.class, "shooterA");

        DcMotor lfB = hardwareMap.get(DcMotor.class, "leftFrontB");
        DcMotor rfB = hardwareMap.get(DcMotor.class, "rightFrontB");
        DcMotor lbB = hardwareMap.get(DcMotor.class, "leftBackB");
        DcMotor rbB = hardwareMap.get(DcMotor.class, "rightBackB");
        DcMotor shB = hardwareMap.get(DcMotor.class, "shooterB");

        ElapsedTime timer = new ElapsedTime();
        telemetry.addData("status", "dual corridors");
        telemetry.update();
        waitForStart();
        timer.reset();

        // ── B 南撤：沿 +x 开到 x≈0，避开 A 的西走廊 ───────────────
        drive(lfB, rfB, lbB, rbB, 0.60);
        sleep(2000);
        stop(lfB, rfB, lbB, rbB);

        // ── A：与 AutoShoot 相同，上西站位 ─────────────────────────
        // ① 左转 90° 朝 +y
        spin(lfA, rfA, lbA, rbA, 1.0);
        sleep(650);
        stop(lfA, rfA, lbA, rbA);
        sleep(200);

        // ② 北进到 y≈+1.27
        drive(lfA, rfA, lbA, rbA, 0.55);
        // 同时 B 左转朝 +y，准备走东走廊
        spin(lfB, rfB, lbB, rbB, 1.0);
        sleep(650);
        stop(lfB, rfB, lbB, rbB);
        sleep(1100);          // A 继续北进补足 ~1750ms
        stop(lfA, rfA, lbA, rbA);
        sleep(150);

        // ③ A 右转 90° 朝 +x；B 东走廊北进
        spin(lfA, rfA, lbA, rbA, -1.0);
        drive(lfB, rfB, lbB, rbB, 0.60);
        sleep(650);
        stop(lfA, rfA, lbA, rbA);

        // ④ A 东进到 s0；B 继续北进
        drive(lfA, rfA, lbA, rbA, 0.50);
        sleep(700);
        stop(lfA, rfA, lbA, rbA);
        sleep(1400);          // B 再北进一段到 y≈1.27
        stop(lfB, rfB, lbB, rbB);
        sleep(150);

        // ⑤ 双车右转对准格口（约 -63°）
        spin(lfA, rfA, lbA, rbA, -1.0);
        spin(lfB, rfB, lbB, rbB, -1.0);
        sleep(460);
        stop(lfA, rfA, lbA, rbA);
        stop(lfB, rfB, lbB, rbB);
        sleep(250);

        // ⑥ 开火
        shA.setPower(1.0);
        shB.setPower(1.0);
        sleep(5000);
        shA.setPower(0.0);
        shB.setPower(0.0);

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
