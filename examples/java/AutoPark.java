package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 30 秒 AUTO：先把车从起点挪出「贴着墙」的判定（LEAVE），
 * 再开进 LOADING ZONE 停车（PARK）。
 *
 * 场地坐标：红方停车区 y ∈ [-1.50, -1.18]，A 车起点 y=-0.43，
 * 需要往 -y 走约 0.8 m。但模拟器的底盘驱动只有 vx（机身 x），
 * 所以这里先原地转 90°，再前进。
 */
@Autonomous(name = "AutoPark")
public class AutoPark extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class, "rightBack");
        ElapsedTime timer = new ElapsedTime();

        telemetry.addData("status", "ready");
        telemetry.update();
        waitForStart();
        timer.reset();

        // 1) LEAVE：先离开起始台（往前一点点，避免贴着墙）
        drive(lf, rf, lb, rb, 0.35);
        sleep(500);
        drive(lf, rf, lb, rb, 0.0);
        sleep(300);

        // 2) 原地转向 -y 方向（左转 90°）
        spin(lf, rf, lb, rb, 1.0);
        sleep(900);
        drive(lf, rf, lb, rb, 0.0);
        sleep(300);

        // 3) 前进进停车区
        drive(lf, rf, lb, rb, 0.35);
        sleep(1200);
        drive(lf, rf, lb, rb, 0.0);

        // 4) 等 AUTO 结束
        while (opModeIsActive()) {
            sleep(200);
        }
        System.out.println("ELAPSED=" + timer.seconds());
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                       double p) {
        lf.setPower(p);
        rf.setPower(p);
        lb.setPower(p);
        rb.setPower(p);
    }

    /** 原地转向：左右两侧反向。 */
    private void spin(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                      double p) {
        lf.setPower(p);
        lb.setPower(p);
        rf.setPower(-p);
        rb.setPower(-p);
    }
}
