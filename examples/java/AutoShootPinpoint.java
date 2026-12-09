package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * 30 s AUTO：Pinpoint 闭环开到红西侧投篮站位，再射击（对照开环 {@link AutoShoot}）。
 *
 * 起点 (-1.24, -0.43) 朝 +x；{@link GoBildaPinpointDriver#resetPosAndIMU()} 后
 * 目标约 (0.55 m, 1.85 m)，航向约 -66°。每圈必须 {@link #idle()} 推进模拟时钟。
 */
@Autonomous(name = "AutoShootPinpoint")
public class AutoShootPinpoint extends LinearOpMode {

    // 对齐开环 AutoShoot 实测站位 ≈(-0.73, 1.46) → 相对起点
    private static final double TARGET_X_M = 0.55;
    private static final double TARGET_Y_M = 1.85;
    private static final double TARGET_HEADING_RAD = Math.toRadians(-66.0);
    private static final double POS_TOL_M = 0.12;
    private static final double HEADING_TOL_RAD = Math.toRadians(8.0);
    private static final double NAV_TIMEOUT_S = 20.0;

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor lb = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rb = hardwareMap.get(DcMotor.class, "rightBack");
        DcMotor shooter = hardwareMap.get(DcMotor.class, "shooter");
        GoBildaPinpointDriver pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime navTimer = new ElapsedTime();

        telemetry.addData("status", "ready (pinpoint)");
        telemetry.update();
        waitForStart();
        timer.reset();

        pinpoint.resetPosAndIMU();

        navTimer.reset();
        boolean atPose = false;
        while (opModeIsActive() && navTimer.seconds() < NAV_TIMEOUT_S && !atPose) {
            pinpoint.update();
            Pose2D pos = pinpoint.getPosition();
            double x = pos.getX(DistanceUnit.METER);
            double y = pos.getY(DistanceUnit.METER);
            double h = pos.getHeading(AngleUnit.RADIANS);

            double ex = TARGET_X_M - x;
            double ey = TARGET_Y_M - y;
            double eh = wrapRad(TARGET_HEADING_RAD - h);

            double c = Math.cos(h), s = Math.sin(h);
            double forward = c * ex + s * ey;
            double strafe = -s * ex + c * ey;

            double kPos = 0.85, kTurn = 1.4;
            double maxV = 0.85, maxW = 0.75;
            forward = clip(forward * kPos, -maxV, maxV);
            strafe = clip(strafe * kPos, -maxV, maxV);
            double turn = clip(eh * kTurn, -maxW, maxW);

            if (Math.hypot(ex, ey) < POS_TOL_M) {
                forward = 0.0;
                strafe = 0.0;
            }
            if (Math.abs(eh) < HEADING_TOL_RAD) {
                turn = 0.0;
            }

            mecanumDrive(lf, rf, lb, rb, forward, strafe, turn);
            // 关键：无 idle/sleep 则模拟时钟不走，车永远不动
            idle();

            atPose = Math.hypot(ex, ey) < POS_TOL_M
                    && Math.abs(eh) < HEADING_TOL_RAD;

            telemetry.addData("pose", "(%.2f, %.2f, %.0f°)", x, y,
                    Math.toDegrees(h));
            telemetry.addData("err", "(%.2f, %.2f, %.0f°)",
                    ex, ey, Math.toDegrees(eh));
            telemetry.update();
        }

        stopDrive(lf, rf, lb, rb);
        sleep(200);

        shooter.setPower(1.0);
        sleep(4500);
        shooter.setPower(0.0);

        while (opModeIsActive()) {
            sleep(200);
        }
        System.out.println("ELAPSED=" + timer.seconds());
    }

    /** 机体系前进/左移/逆时针 → 四驱功率（与 wheels_to_body 对偶，无几何 k）。 */
    private static void mecanumDrive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                                     double forward, double strafe, double rotate) {
        double lfP = forward - strafe + rotate;
        double rfP = forward + strafe - rotate;
        double lbP = forward + strafe + rotate;
        double rbP = forward - strafe - rotate;
        double max = Math.max(Math.abs(lfP), Math.abs(rfP));
        max = Math.max(max, Math.abs(lbP));
        max = Math.max(max, Math.abs(rbP));
        if (max > 1.0) {
            lfP /= max;
            rfP /= max;
            lbP /= max;
            rbP /= max;
        }
        lf.setPower(lfP);
        rf.setPower(rfP);
        lb.setPower(lbP);
        rb.setPower(rbP);
    }

    private static void stopDrive(DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb) {
        mecanumDrive(lf, rf, lb, rb, 0.0, 0.0, 0.0);
    }

    private static double wrapRad(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
