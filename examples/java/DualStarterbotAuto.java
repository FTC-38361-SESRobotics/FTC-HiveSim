package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 红队双车观赛 AUTO — 官方 StarterBot 命名 + LinearOpMode。
 *
 * 原则：每步只做一件事（转 / 直线 / 停稳），功率中等，段末 settle，
 * 避免贴墙原地拧、左右蛇行和翘头。B 全程让路，A 独自完成
 * 进场 → 瞄准齐射 → 收球补射 → LEAVE。
 *
 * 配套：{@code robot_config_starterbot_AB.yaml}
 */
@Autonomous(name = "Dual Starterbot Auto", group = "Robot")
public class DualStarterbotAuto extends LinearOpMode {

    private DcMotor leftFrontA, rightFrontA, leftBackA, rightBackA;
    private DcMotor leftFrontB, rightFrontB, leftBackB, rightBackB;
    private DcMotor launcherA, launcherB, intakeA, intakeB;
    private final ElapsedTime runtime = new ElapsedTime();

    private static final double DRIVE = 0.50;
    private static final double TURN = 0.85;
    private static final int SETTLE_MS = 220;

    @Override
    public void runOpMode() {
        leftFrontA = hardwareMap.get(DcMotor.class, "left_front_drive_A");
        rightFrontA = hardwareMap.get(DcMotor.class, "right_front_drive_A");
        leftBackA = hardwareMap.get(DcMotor.class, "left_back_drive_A");
        rightBackA = hardwareMap.get(DcMotor.class, "right_back_drive_A");
        launcherA = hardwareMap.get(DcMotor.class, "launcher_A");
        intakeA = hardwareMap.get(DcMotor.class, "intake_A");

        leftFrontB = hardwareMap.get(DcMotor.class, "left_front_drive_B");
        rightFrontB = hardwareMap.get(DcMotor.class, "right_front_drive_B");
        leftBackB = hardwareMap.get(DcMotor.class, "left_back_drive_B");
        rightBackB = hardwareMap.get(DcMotor.class, "right_back_drive_B");
        launcherB = hardwareMap.get(DcMotor.class, "launcher_B");
        intakeB = hardwareMap.get(DcMotor.class, "intake_B");

        brake(leftFrontA, rightFrontA, leftBackA, rightBackA);
        brake(leftFrontB, rightFrontB, leftBackB, rightBackB);

        telemetry.addData("Status", "Initialized — staged relay");
        telemetry.update();
        waitForStart();
        runtime.reset();

        // 1. B 静止让路（G304 已贴墙，禁止倒车顶墙）
        phase("1 B hold clear");
        stopDrive(leftFrontB, rightFrontB, leftBackB, rightBackB);
        sleep(400);

        // 2. A 离开西墙（先平移再转向，避免贴墙空转）
        phase("2 A leave wall");
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, DRIVE, 550);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);

        // 3. A 转到北上航向
        phase("3 A face field-north");
        turn(leftFrontA, rightFrontA, leftBackA, rightBackA, TURN, 520);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);

        // 4. A 北上进入射击走廊
        phase("4 A drive to shot corridor");
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, DRIVE, 3000);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);

        // 5. A 微调朝向蜂巢
        phase("5 A square to hive");
        turn(leftFrontA, rightFrontA, leftBackA, rightBackA, -TURN, 520);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, 0.45, 450);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        turn(leftFrontA, rightFrontA, leftBackA, rightBackA, -TURN, 720);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);

        // 6. 预装齐射（TIP）
        phase("6 A preload volley");
        launcherA.setPower(1.0);
        sleep(4800);
        launcherA.setPower(0.0);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);

        // 7. 转向花园方向收球（红 GARDEN = 西北）
        phase("7 A collect garden");
        intakeA.setPower(1.0);
        turn(leftFrontA, rightFrontA, leftBackA, rightBackA, TURN, 650);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, DRIVE, 900);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, -0.40, 700);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        intakeA.setPower(0.0);

        // 8. 回瞄补射
        phase("8 A re-aim volley");
        turn(leftFrontA, rightFrontA, leftBackA, rightBackA, -TURN, 550);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        launcherA.setPower(1.0);
        // B 东进离墙（LEAVE 展示）
        go(leftFrontB, rightFrontB, leftBackB, rightBackB, DRIVE, 3200);
        launcherA.setPower(0.0);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        settle(leftFrontB, rightFrontB, leftBackB, rightBackB);

        // 9. 双车离开围墙接触
        phase("9 LEAVE");
        go(leftFrontA, rightFrontA, leftBackA, rightBackA, DRIVE, 700);
        go(leftFrontB, rightFrontB, leftBackB, rightBackB, DRIVE, 500);
        settle(leftFrontA, rightFrontA, leftBackA, rightBackA);
        settle(leftFrontB, rightFrontB, leftBackB, rightBackB);

        while (opModeIsActive()) {
            telemetry.addData("Status", "Done");
            telemetry.addData("Runtime", runtime.seconds());
            telemetry.update();
            sleep(200);
        }
        System.out.println("ELAPSED=" + runtime.seconds());
    }

    private void phase(String name) {
        telemetry.addData("Phase", name);
        telemetry.addData("Runtime", runtime.seconds());
        telemetry.update();
    }

    private void go(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                    double power, int ms) {
        drive(lf, rf, lb, rb, power);
        sleep(ms);
        stopDrive(lf, rf, lb, rb);
    }

    private void turn(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                      double power, int ms) {
        spin(lf, rf, lb, rb, power);
        sleep(ms);
        stopDrive(lf, rf, lb, rb);
    }

    private void settle(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        stopDrive(lf, rf, lb, rb);
        sleep(SETTLE_MS);
    }

    private void brake(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p) {
        lf.setPower(p);
        rf.setPower(p);
        lb.setPower(p);
        rb.setPower(p);
    }

    private void stopDrive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        drive(lf, rf, lb, rb, 0.0);
    }

    private void spin(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb, double p) {
        lf.setPower(p);
        lb.setPower(p);
        rf.setPower(-p);
        rb.setPower(-p);
    }
}
