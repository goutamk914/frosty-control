package org.firstinspires.ftc.teamcode.doubleshooter.tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.doubleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.GoalAim;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Limelight;

/**
 * Limelight check: AprilTags on pipeline 0, balls on pipeline 1.
 *
 *   - Shows the closest tag (id/tx/ty/area) and the Limelight botpose next to odometry.
 *     Place the robot at a measured spot to verify the Pedro conversion in localize().
 *   - HOLD left trigger: turn onto the tag (GoalAim) — checks the aim sign and gains.
 *   - A: snap odometry to the Limelight pose.
 *   - dpad up = AprilTag pipeline, dpad down = ball pipeline (tag and ball reads
 *     only work on their own pipeline).
 */
@TeleOp(name = "2S Limelight Test", group = "Double Shooter")
public class LimelightTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(FieldPositions.start(false));
        Limelight limelight = new Limelight(hardwareMap);

        telemetry.addLine("dpad up = AprilTags, dpad down = balls");
        telemetry.update();
        waitForStart();

        boolean prevA = false;
        while (opModeIsActive()) {
            limelight.update();

            if (gamepad1.dpad_up)
                limelight.useAprilTagPipeline();
            if (gamepad1.dpad_down)
                limelight.useBallPipeline();

            Limelight.TagTarget tag = limelight.getTag(-1);
            Pose odo = follower.pose();
            if (gamepad1.left_trigger > 0.3)
                follower.manual(0, 0, GoalAim.turnPower(odo, false, tag));
            else
                follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            Pose fix = limelight.localize();
            if (gamepad1.a && !prevA && fix != null)
                follower.setPose(fix);
            prevA = gamepad1.a;
            follower.update();

            telemetry.addData("Limelight", limelight.getTelemetry());
            telemetry.addData("Tags in view", limelight.getTagCount());
            telemetry.addData("Closest tag", tag.valid ? "id " + tag.id : "none");
            telemetry.addData("tx / ty / area", "%.1f / %.1f / %.2f", tag.tx, tag.ty, tag.area);
            telemetry.addData("Odometry", "x=%.1f y=%.1f h=%.1f", odo.x(), odo.y(), Math.toDegrees(odo.heading()));
            telemetry.addData("Limelight pose", fix == null ? "no fix"
                    : String.format("x=%.1f y=%.1f h=%.1f", fix.x(), fix.y(), Math.toDegrees(fix.heading())));
            Limelight.BallTarget ball = limelight.getBallTarget();
            telemetry.addData("Best ball", ball.valid
                    ? String.format("tx=%.1f ty=%.1f area=%.2f %s", ball.tx, ball.ty, ball.area, ball.className)
                    : "none");
            telemetry.update();
        }
    }
}
