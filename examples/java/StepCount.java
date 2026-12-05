package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
/** 只做固定步数，打印最终模拟时间——用来判定 Java 与 Python 的步数是否严格对应。 */
@Autonomous(name="StepCount")
public class StepCount extends LinearOpMode {
    @Override public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        ElapsedTime t = new ElapsedTime();
        waitForStart();
        t.reset();
        lf.setPower(0.5);
        sleep(1000);
        lf.setPower(0.0);
        System.out.println("AFTER_1000MS simTime=" + getRuntime());
    }
}
