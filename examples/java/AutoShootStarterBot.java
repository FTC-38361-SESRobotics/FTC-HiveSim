package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 与 {@link AutoShoot} 同路径，端口名对齐 goBILDA 官方 StarterBot TeleOp。
 *
 * 配套：{@code examples/java/robot_config_starterbot_A.yaml}
 * （左侧 inverted:true 承担官方 setDirection(REVERSE) 的功率镜像）
 */
@Autonomous(name = "AutoShootStarterBot")
public class AutoShootStarterBot extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "left_front_drive");
        DcMotor rf = hardwareMap.get(DcMotor.class, "right_front_drive");
        DcMotor lb = hardwareMap.get(DcMotor.class, "left_back_drive");
        DcMotor rb = hardwareMap.get(DcMotor.class, "right_back_drive");
        DcMotor launcher = hardwareMap.get(DcMotor.class, "launcher");
        ElapsedTime timer = new ElapsedTime();

        telemetry.addData("status", "starterbot ready");
        telemetry.update();
        waitForStart();
        timer.reset();

        spin(lf, rf, lb, rb, 1.0);
        sleep(520);
        stopDrive(lf, rf, lb, rb);
        sleep(150);

        drive(lf, rf, lb, rb, 0.55);
        sleep(2100);
        stopDrive(lf, rf, lb, rb);
        sleep(150);

        spin(lf, rf, lb, rb, -1.0);
        sleep(520);
        stopDrive(lf, rf, lb, rb);
        sleep(150);

        drive(lf, rf, lb, rb, 0.50);
        sleep(900);
        stopDrive(lf, rf, lb, rb);
        sleep(150);

        spin(lf, rf, lb, rb, -1.0);
        sleep(420);
        stopDrive(lf, rf, lb, rb);
        sleep(250);

        launcher.setPower(1.0);
        sleep(4500);
        launcher.setPower(0.0);

        while (opModeIsActive()) {
            sleep(200);
        }
        System.out.println("ELAPSED=" + timer.seconds());
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                       double p) {
        lf.setPower(p); rf.setPower(p); lb.setPower(p); rb.setPower(p);
    }

    private void stopDrive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        drive(lf, rf, lb, rb, 0.0);
    }

    private void spin(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                      double p) {
        lf.setPower(p); lb.setPower(p);
        rf.setPower(-p); rb.setPower(-p);
    }
}
