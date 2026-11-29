package org.firstinspires.ftc.teamcode.doubleshooter.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.doubleshooter.RobotConfig;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Turret;

import java.util.List;

/**
 * Bench test for every shooter in {@link RobotConfig}, no driving. Turrets must face
 * straight ahead at INIT.
 *
 *   left / right bumper   select shooter (when the robot has two)
 *   right trigger         spin the selected flywheel (hold); dpad up / down = +/-25 ticks/s
 *   dpad left / right     selected turret +5 / -5 degrees      A  turret straight ahead
 *   B                     selected stopper FIRE (hold), otherwise HOLD
 *   X / Y                 ramp forward / reverse (hold)
 *
 * Use it to: check each flywheel, turret and stopper direction; measure
 * Turret.TICKS_PER_DEGREE (set 90 and check it's really 90); find the turret travel
 * limits; tune the flywheel PIDF (watch how fast it reaches and holds speed).
 */
@TeleOp(name = "2S Scorer Test", group = "Double Shooter")
public class ScorerTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        ShooterModule[] modules = RobotConfig.buildShooters(hardwareMap);
        Ramp ramp = new Ramp(hardwareMap);

        telemetry.addLine(RobotConfig.NAME + ": " + modules.length + " shooter(s). Turrets must face straight ahead now.");
        telemetry.update();
        waitForStart();

        int selected = 0;
        double[] angle = new double[modules.length];
        double[] velocity = new double[modules.length];
        java.util.Arrays.fill(velocity, Shooter.DEFAULT_VELOCITY);
        boolean prevLB = false, prevRB = false, prevLeft = false, prevRight = false, prevUp = false, prevDown = false;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs)
                hub.clearBulkCache();

            if (gamepad1.left_bumper && !prevLB) selected = (selected + modules.length - 1) % modules.length;
            if (gamepad1.right_bumper && !prevRB) selected = (selected + 1) % modules.length;
            ShooterModule m = modules[selected];

            if (gamepad1.dpad_left && !prevLeft) angle[selected] += 5;
            if (gamepad1.dpad_right && !prevRight) angle[selected] -= 5;
            if (gamepad1.a) angle[selected] = 0;
            angle[selected] = Math.max(Turret.MIN_ANGLE_DEG, Math.min(Turret.MAX_ANGLE_DEG, angle[selected]));
            if (m.turret != null)
                m.turret.setAngle(angle[selected]);

            if (gamepad1.dpad_up && !prevUp) velocity[selected] += 25;
            if (gamepad1.dpad_down && !prevDown) velocity[selected] -= 25;
            prevLB = gamepad1.left_bumper;
            prevRB = gamepad1.right_bumper;
            prevLeft = gamepad1.dpad_left;
            prevRight = gamepad1.dpad_right;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            m.shooter.setVelocity(velocity[selected]);
            if (gamepad1.right_trigger > 0.3) {
                if (!m.shooter.isRunning()) m.shooter.start();
            } else if (m.shooter.isRunning()) {
                m.shooter.stop();
            }

            if (gamepad1.b) m.stopper.fire();
            else m.stopper.hold();

            if (gamepad1.x) ramp.start();
            else if (gamepad1.y) ramp.reverse();
            else ramp.stop();

            telemetry.addData("Selected", "%s (%d of %d)", m.label, selected + 1, modules.length);
            for (ShooterModule each : modules) {
                each.shooter.update();
                telemetry.addData(each.label, "flywheel %s%s | stopper %.2f",
                        each.shooter.getTelemetry(),
                        each.turret == null ? "" : " | turret " + each.turret.getTelemetry(),
                        each.stopper.getPosition());
            }
            telemetry.addData("Selected current", "%.2f A", m.shooter.getCurrent());
            telemetry.addData("Ramp", ramp.getTelemetry());
            telemetry.update();
        }
        for (ShooterModule each : modules)
            each.stop();
        ramp.stop();
    }
}
