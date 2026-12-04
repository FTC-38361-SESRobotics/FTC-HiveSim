package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
@Autonomous(name="DiagTest")
public class DiagTest extends LinearOpMode {
    @Override public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        waitForStart();
        System.out.println("A active=" + opModeIsActive() + " t=" + getRuntime());
        lf.setPower(1.0);
        for (int i = 0; i < 5; i++) {
            sleep(200);
            System.out.println("B i=" + i + " active=" + opModeIsActive()
                + " t=" + getRuntime() + " power=" + lf.getPower());
        }
        lf.setPower(0.0);
        sleep(100);
        System.out.println("C done t=" + getRuntime());
    }
}
