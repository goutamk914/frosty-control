package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Stopper;

/**
 * Stopper servo test — servo only, no intake or drive. Use it to find
 * {@link Stopper#HOLD_POSITION} / {@link Stopper#FIRE_POSITION} and the servo direction.
 *
 *   A                 HOLD position          B                  FIRE position
 *   dpad up / down    nudge the servo +/- 0.01
 *   dpad right / left nudge the servo +/- 0.001
 */
@TeleOp(name = "Stopper Test", group = "Testing")
public class StopperTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Stopper stopper = new Stopper(hardwareMap);
        waitForStart();
        boolean prevUp = false, prevDown = false, prevRight = false, prevLeft = false;
        while (opModeIsActive()) {
            if (gamepad1.a)
                stopper.hold();
            if (gamepad1.b)
                stopper.shoot();
            if (gamepad1.dpad_up && !prevUp)
                stopper.setPosition(stopper.getPosition() + 0.01);
            if (gamepad1.dpad_down && !prevDown)
                stopper.setPosition(stopper.getPosition() - 0.01);
            if (gamepad1.dpad_right && !prevRight)
                stopper.setPosition(stopper.getPosition() + 0.001);
            if (gamepad1.dpad_left && !prevLeft)
                stopper.setPosition(stopper.getPosition() - 0.001);
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevRight = gamepad1.dpad_right;
            prevLeft = gamepad1.dpad_left;

            telemetry.addData("Stopper", stopper.getTelemetry());
            telemetry.addData("Servo position", "%.3f", stopper.getPosition());
            telemetry.addData("HOLD / FIRE", "%.3f / %.3f", Stopper.HOLD_POSITION, Stopper.FIRE_POSITION);
            telemetry.update();
        }
        stopper.hold();
    }
}
