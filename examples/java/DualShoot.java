package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 双车齐射 AUTO（分走廊，避免互撞）。
 *
 * 配套：{@code examples/java/robot_config_AB.yaml}
 * 时序与 {@link AutoShoot} 同一套 StarterBot + field_collision 标定。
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

        // B 南撤：沿 +x 开到 x≈0
        drive(lfB, rfB, lbB, rbB, 0.60);
        sleep(2000);
        stop(lfB, rfB, lbB, rbB);

        // A：上西站位（与 AutoShoot 同节拍）
        spin(lfA, rfA, lbA, rbA, 1.0);
        sleep(520);
        stop(lfA, rfA, lbA, rbA);
        sleep(150);

        drive(lfA, rfA, lbA, rbA, 0.55);
        spin(lfB, rfB, lbB, rbB, 1.0);
        sleep(520);
        stop(lfB, rfB, lbB, rbB);
        sleep(1580);          // A 北进补足 ~2100
        stop(lfA, rfA, lbA, rbA);
        sleep(150);

        spin(lfA, rfA, lbA, rbA, -1.0);
        drive(lfB, rfB, lbB, rbB, 0.60);
        sleep(520);
        stop(lfA, rfA, lbA, rbA);

        drive(lfA, rfA, lbA, rbA, 0.50);
        sleep(900);
        stop(lfA, rfA, lbA, rbA);
        sleep(1400);
        stop(lfB, rfB, lbB, rbB);
        sleep(150);

        spin(lfA, rfA, lbA, rbA, -1.0);
        spin(lfB, rfB, lbB, rbB, -1.0);
        sleep(420);
        stop(lfA, rfA, lbA, rbA);
        stop(lfB, rfB, lbB, rbB);
        sleep(250);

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
