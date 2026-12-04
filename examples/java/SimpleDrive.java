package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/** 最小端到端验证：前进 1 秒、转 0.5 秒、停。 */
@Autonomous(name = "SimpleDrive")
public class SimpleDrive extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class, "rightBack");

        telemetry.addData("status", "init");
        telemetry.update();
        waitForStart();

        telemetry.addData("t0", getRuntime());
        drive(lf, rf, lb, rb, 1.0);
        sleep(1000);

        drive(lf, rf, lb, rb, 0.0);
        sleep(500);
        telemetry.addData("done", getRuntime());
        telemetry.update();
    }

    private void drive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                       double p) {
        lf.setPower(p);
        rf.setPower(p);
        lb.setPower(p);
        rb.setPower(p);
    }
}
