package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 红队 B 车 AUTO — 官方 StarterBot 结构（南走廊版）。
 *
 * 与 {@link StarterbotAutoA} 同硬件约定；路径先东撤再北上东站位，避免与 A 抢道。
 * 节拍对齐 {@link DualShoot} 的 B 走廊。上场双车请用 {@link DualStarterbotAuto}。
 */
@Autonomous(name = "Starterbot Auto B", group = "Robot")
public class StarterbotAutoB extends LinearOpMode {

    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor launcher = null;
    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotor.class, "launcher");

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();

        // B 南撤：沿 +x
        drive(0.60);
        sleep(2000);
        stopDrive();

        spin(1.0);
        sleep(520);
        stopDrive();
        sleep(150);

        drive(0.60);
        sleep(2020);          // 与 DualShoot B 北进总时长对齐
        stopDrive();
        sleep(150);

        spin(-1.0);
        sleep(700);
        stopDrive();
        sleep(250);

        launcher.setPower(1.0);
        sleep(4500);
        launcher.setPower(0.0);

        while (opModeIsActive()) {
            telemetry.addData("Status", "Done");
            telemetry.addData("Runtime", runtime.seconds());
            telemetry.update();
            sleep(200);
        }
        System.out.println("ELAPSED=" + runtime.seconds());
    }

    private void drive(double p) {
        leftFrontDrive.setPower(p);
        rightFrontDrive.setPower(p);
        leftBackDrive.setPower(p);
        rightBackDrive.setPower(p);
    }

    private void stopDrive() {
        drive(0.0);
    }

    private void spin(double p) {
        leftFrontDrive.setPower(p);
        leftBackDrive.setPower(p);
        rightFrontDrive.setPower(-p);
        rightBackDrive.setPower(-p);
    }
}
