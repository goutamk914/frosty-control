package org.firstinspires.ftc.teamcode.doubleshooter.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.BallIntakeController;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Intake;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Limelight;

/**
 * Tests the vision ball chase on its own, in two steps:
 *   1) DETECTION, no motion: telemetry always shows the best ball (tx/ty/area/class).
 *      Check the tx sign (ball on the right = positive) and note area/ty when a ball is
 *      just about to leave the bottom of the frame — those set CLOSE_AREA_PCT /
 *      CLOSE_TY_DEG in BallIntakeController.
 *   2) CHASE: HOLD right bumper and the robot chases balls until it has 4 (same code
 *      the auto runs). Release to take back over.
 *
 *   sticks  drive      A  collect      B  eject      Y  reset ball count
 */
@TeleOp(name = "2S Ball Intake Test", group = "Double Shooter")
public class BallIntakeTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Limelight limelight = new Limelight(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        BallIntakeController chase = new BallIntakeController(follower, limelight, intake);

        // Stay on the ball pipeline so detection telemetry is live even when idle.
        limelight.useBallPipeline();

        telemetry.addLine("HOLD right bumper = chase balls until full");
        telemetry.update();
        waitForStart();

        boolean wasEngaged = false;
        while (opModeIsActive()) {
            limelight.update();
            intake.update();

            boolean engage = gamepad1.right_bumper;
            if (engage) {
                if (!wasEngaged)
                    chase.begin();
                chase.update();
            } else {
                if (wasEngaged) {
                    chase.end();
                    limelight.useBallPipeline();
                }
                follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
                if (gamepad1.a)
                    intake.collect();
                else if (gamepad1.b)
                    intake.eject();
                else
                    intake.stop();
                if (gamepad1.y)
                    intake.setCount(0);
            }
            wasEngaged = engage;
            follower.update();

            Limelight.BallTarget t = limelight.getBallTarget();
            telemetry.addData("Engaged", engage);
            telemetry.addData("Chase", chase.getTelemetry());
            telemetry.addData("Balls held", "%d/%d", intake.getCount(), BallCounter.MAX_BALLS);
            telemetry.addData("Balls in view", limelight.getBallCount());
            telemetry.addData("Best ball", t.valid ? "YES" : "none");
            telemetry.addData("tx (deg, + = right)", "%.1f", t.tx);
            telemetry.addData("ty (deg, - = low)", "%.1f", t.ty);
            telemetry.addData("area (%)", "%.2f", t.area);
            telemetry.addData("class / conf", "%s / %.2f", t.className, t.confidence);
            telemetry.addData("Camera", limelight.getTelemetry());
            telemetry.update();
        }
        chase.end();
        intake.stop();
    }
}
