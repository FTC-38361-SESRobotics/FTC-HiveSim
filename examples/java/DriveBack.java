package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
/** 半速向 -x 走 0.4 秒（约 0.44 m），在场内留足余量。 */
@Autonomous(name="DriveBack")
public class DriveBack extends LinearOpMode {
    @Override public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class,"leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class,"rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class,"leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class,"rightBack");
        waitForStart();
        lf.setPower(-0.3); rf.setPower(-0.3); lb.setPower(-0.3); rb.setPower(-0.3);
        sleep(400);
        lf.setPower(0.0); rf.setPower(0.0); lb.setPower(0.0); rb.setPower(0.0);
        System.out.println("T=" + getRuntime());
    }
}
