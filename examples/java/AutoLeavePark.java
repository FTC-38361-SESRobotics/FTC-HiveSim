package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** 完整 30 秒 AUTO：先离台（LEAVE），再开回装载区停车（PARK）。 */
@Autonomous(name="AutoLeavePark")
public class AutoLeavePark extends LinearOpMode {
    @Override public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class,"leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class,"rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class,"leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class,"rightBack");
        ElapsedTime timer = new ElapsedTime();

        telemetry.addData("status","ready");
        telemetry.update();
        waitForStart();
        timer.reset();

        // 1) 慢慢离开起始台
        drive(lf,rf,lb,rb, 0.25);
        sleep(700);
        drive(lf,rf,lb,rb, 0.0);

        // 2) 用模拟时钟等待，等到 AUTO 剩 ~8 秒
        while (opModeIsActive() && timer.seconds() < 20.0) {
            sleep(200);
        }

        // 3) 开回停车区（向 -x 方向短暂倒车）
        drive(lf,rf,lb,rb, -0.35);
        sleep(600);
        drive(lf,rf,lb,rb, 0.0);

        // 4) 剩余时间保持不动
        while (opModeIsActive()) { sleep(200); }
        System.out.println("ELAPSED=" + timer.seconds());
    }
    private void drive(DcMotor lf,DcMotor rf,DcMotor lb,DcMotor rb,double p){
        lf.setPower(p); rf.setPower(p); lb.setPower(p); rb.setPower(p);
    }
}
