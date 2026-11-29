package org.firstinspires.ftc.teamcode.singleshooter.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.singleshooter.RobotConfig;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Stopper;

/**
 * Same as DECODE's Blocker Test: nudge a stopper servo to find HOLD_POSITION and
 * FIRE_POSITION for {@link Stopper}.
 *   left / right bumper   select stopper (when the robot has two shooters)
 *   dpad up / down        move the servo a little
 *   A / B                 jump to the current HOLD / FIRE positions
 */
@TeleOp(name = "1S Stopper Test", group = "Single Shooter")
public class StopperTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        ShooterModule[] modules = RobotConfig.buildShooters(hardwareMap);
        waitForStart();
        int selected = 0;
        boolean prevLB = false, prevRB = false;
        while(opModeIsActive()) {
            if (gamepad1.left_bumper && !prevLB) selected = (selected + modules.length - 1) % modules.length;
            if (gamepad1.right_bumper && !prevRB) selected = (selected + 1) % modules.length;
            prevLB = gamepad1.left_bumper;
            prevRB = gamepad1.right_bumper;
            Stopper stopper = modules[selected].stopper;
            if(gamepad1.dpad_up)
                stopper.setPosition(stopper.getPosition() + 0.0001);
            if(gamepad1.dpad_down)
                stopper.setPosition(stopper.getPosition() - 0.0001);
            if(gamepad1.a)
                stopper.hold();
            if(gamepad1.b)
                stopper.setPosition(Stopper.FIRE_POSITION);
            telemetry.addData("Stopper", "%s (%d of %d)", modules[selected].label, selected + 1, modules.length);
            telemetry.addData("Servo Position", stopper.getPosition());
            telemetry.addData("HOLD / FIRE", "%.3f / %.3f", Stopper.HOLD_POSITION, Stopper.FIRE_POSITION);
            telemetry.update();
        }
    }
}
