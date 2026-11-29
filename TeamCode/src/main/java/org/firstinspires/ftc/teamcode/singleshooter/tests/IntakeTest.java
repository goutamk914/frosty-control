package org.firstinspires.ftc.teamcode.singleshooter.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Intake;

/**
 * Intake + ball-counting test. Use it to tune {@link BallCounter#TRIGGER_IN} /
 * {@link BallCounter#RELEASE_IN}: note the entry/exit distances with no ball and with a
 * ball in front of each sensor, then pass balls through and check the count.
 *
 *   right bumper  collect      left bumper  eject      right trigger  feed (score)
 *   A             reset count  sticks       drive
 */
@TeleOp(name = "1S Intake Test", group = "Single Shooter")
public class IntakeTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        Follower follower = Constants.create(hardwareMap);
        waitForStart();
        while (opModeIsActive()) {
            intake.update();
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            follower.update();

            if (gamepad1.right_trigger > 0.3)
                intake.feed();
            else if (gamepad1.right_bumper)
                intake.collect();
            else if (gamepad1.left_bumper)
                intake.eject();
            else
                intake.stop();
            if (gamepad1.a)
                intake.setCount(0);

            telemetry.addData("Balls", "%d/%d", intake.getCount(), BallCounter.MAX_BALLS);
            telemetry.addData("State", intake.getState());
            telemetry.addData("Entry distance (in)", "%.2f", intake.getEntryDistance());
            telemetry.addData("Exit distance (in)", "%.2f", intake.getExitDistance());
            telemetry.addData("Thresholds", "trigger < %.1f, release > %.1f",
                    BallCounter.TRIGGER_IN, BallCounter.RELEASE_IN);
            telemetry.update();
        }
        intake.stop();
    }
}
