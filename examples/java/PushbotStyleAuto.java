package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * FTC 风格的 AUTO 程序示例（不含 SDK，仅用于演示「用户上传的 .java 长什么样」）。
 *
 * 真实 FTC 程序就是这种结构：extends LinearOpMode，重写 runOpMode()，
 * 用 hardwareMap 按名字拿硬件，用 sleep/while 控制时序。
 */
@Autonomous(name = "PushbotStyleAuto")
public class PushbotStyleAuto extends LinearOpMode {

    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor intake;
    private DcMotor shooter;
    private Servo hood;
    private DistanceSensor distanceFront;

    @Override
    public void runOpMode() {
        leftFront  = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        intake     = hardwareMap.get(DcMotor.class, "intake");
        shooter    = hardwareMap.get(DcMotor.class, "shooter");
        hood       = hardwareMap.get(Servo.class, "hood");
        distanceFront = hardwareMap.get(DistanceSensor.class, "distanceFront");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        // 1) 低头、开车 1.2 s
        hood.setPosition(0.3);
        drive(0.6, 0.6);
        sleep(1200);
        drive(0.0, 0.0);

        // 2) 用距离传感器逼近墙
        while (opModeIsActive() && distanceFront.getDistance(null) > 40.0) {
            drive(0.3, 0.3);
        }
        drive(0.0, 0.0);

        // 3) 开进料 + 打满发射轮
        intake.setPower(1.0);
        shooter.setPower(1.0);
        sleep(900);

        // 4) 收尾
        intake.setPower(0.0);
        shooter.setPower(0.0);
        telemetry.addData("Status", "Done");
        telemetry.update();
    }

    private void drive(double l, double r) {
        leftFront.setPower(l);
        rightFront.setPower(-r);
    }
}
