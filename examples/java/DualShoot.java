package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 双车观赛（与 {@link DualStarterbotAuto} 同流程，旧端口名）。
 * 配套：{@code robot_config_AB.yaml}
 */
@Autonomous(name = "DualShoot")
public class DualShoot extends LinearOpMode {

    private static final double DRIVE = 0.50;
    private static final double TURN = 0.85;
    private static final int SETTLE_MS = 220;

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

        ElapsedTime timer = new ElapsedTime();
        telemetry.addData("status", "staged relay");
        telemetry.update();
        waitForStart();
        timer.reset();

        stop(lfB, rfB, lbB, rbB);
        sleep(400);

        go(lfA, rfA, lbA, rbA, DRIVE, 550);
        settle(lfA, rfA, lbA, rbA);
        turn(lfA, rfA, lbA, rbA, TURN, 520);
        settle(lfA, rfA, lbA, rbA);
        go(lfA, rfA, lbA, rbA, DRIVE, 3000);
        settle(lfA, rfA, lbA, rbA);
        turn(lfA, rfA, lbA, rbA, -TURN, 520);
        settle(lfA, rfA, lbA, rbA);
        go(lfA, rfA, lbA, rbA, 0.45, 450);
        settle(lfA, rfA, lbA, rbA);
        turn(lfA, rfA, lbA, rbA, -TURN, 720);
        settle(lfA, rfA, lbA, rbA);

        shA.setPower(1.0);
        sleep(4800);
        shA.setPower(0.0);
        settle(lfA, rfA, lbA, rbA);

        turn(lfA, rfA, lbA, rbA, TURN, 650);
        settle(lfA, rfA, lbA, rbA);
        go(lfA, rfA, lbA, rbA, DRIVE, 900);
        settle(lfA, rfA, lbA, rbA);
        go(lfA, rfA, lbA, rbA, -0.40, 700);
        settle(lfA, rfA, lbA, rbA);

        turn(lfA, rfA, lbA, rbA, -TURN, 550);
        settle(lfA, rfA, lbA, rbA);
        shA.setPower(1.0);
        go(lfB, rfB, lbB, rbB, DRIVE, 3200);
        shA.setPower(0.0);
        settle(lfA, rfA, lbA, rbA);
        settle(lfB, rfB, lbB, rbB);

        go(lfA, rfA, lbA, rbA, DRIVE, 700);
        go(lfB, rfB, lbB, rbB, DRIVE, 500);
        settle(lfA, rfA, lbA, rbA);
        settle(lfB, rfB, lbB, rbB);

        while (opModeIsActive()) {
            sleep(200);
        }
        System.out.println("ELAPSED=" + timer.seconds());
    }

    private void go(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p, int ms) {
        drive(lf, rf, lb, rb, p);
        sleep(ms);
        stop(lf, rf, lb, rb);
    }

    private void turn(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p, int ms) {
        spin(lf, rf, lb, rb, p);
        sleep(ms);
        stop(lf, rf, lb, rb);
    }

    private void settle(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        stop(lf, rf, lb, rb);
        sleep(SETTLE_MS);
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p) {
        lf.setPower(p); rf.setPower(p); lb.setPower(p); rb.setPower(p);
    }

    private void stop(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        drive(lf, rf, lb, rb, 0.0);
    }

    private void spin(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p) {
        lf.setPower(p); lb.setPower(p);
        rf.setPower(-p); rb.setPower(-p);
    }
}
