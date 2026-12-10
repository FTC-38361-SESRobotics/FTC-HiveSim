package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 红队 A 车 AUTO — 与 DualStarterbotAuto 中 A 的分步对齐（单车调试）。
 * 配套：{@code robot_config_starterbot_A.yaml}
 */
@Autonomous(name = "Starterbot Auto A", group = "Robot")
public class StarterbotAutoA extends LinearOpMode {

    private DcMotor leftFrontDrive, leftBackDrive, rightFrontDrive, rightBackDrive;
    private DcMotor launcher, intake;
    private final ElapsedTime runtime = new ElapsedTime();

    private static final double DRIVE = 0.50;
    private static final double TURN = 0.85;
    private static final int SETTLE_MS = 220;

    @Override
    public void runOpMode() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotor.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();

        go(DRIVE, 550);
        settle();
        turn(TURN, 520);
        settle();
        go(DRIVE, 3000);
        settle();
        turn(-TURN, 520);
        settle();
        go(0.45, 450);
        settle();
        turn(-TURN, 720);
        settle();

        launcher.setPower(1.0);
        sleep(4500);
        launcher.setPower(0.0);
        settle();

        intake.setPower(1.0);
        turn(TURN, 650);
        settle();
        go(DRIVE, 900);
        settle();
        go(-0.40, 700);
        settle();
        intake.setPower(0.0);

        turn(-TURN, 550);
        settle();
        launcher.setPower(1.0);
        sleep(3200);
        launcher.setPower(0.0);
        settle();

        go(DRIVE, 700);
        settle();

        while (opModeIsActive()) {
            telemetry.addData("Status", "Done");
            telemetry.addData("Runtime", runtime.seconds());
            telemetry.update();
            sleep(200);
        }
        System.out.println("ELAPSED=" + runtime.seconds());
    }

    private void go(double power, int ms) {
        drive(power);
        sleep(ms);
        stopDrive();
    }

    private void turn(double power, int ms) {
        spin(power);
        sleep(ms);
        stopDrive();
    }

    private void settle() {
        stopDrive();
        sleep(SETTLE_MS);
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
