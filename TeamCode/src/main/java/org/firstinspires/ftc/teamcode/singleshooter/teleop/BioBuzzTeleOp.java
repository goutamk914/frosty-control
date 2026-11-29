package org.firstinspires.ftc.teamcode.singleshooter.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.singleshooter.AlignmentCalculator;
import org.firstinspires.ftc.teamcode.singleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.singleshooter.PoseStorage;
import org.firstinspires.ftc.teamcode.singleshooter.RobotConfig;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallIntakeController;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.GoalAim;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Intake;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Scorer;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.ShooterModule;

import java.util.List;

/**
 * BioBuzz TeleOp (shared by {@link RedTeleOp} / {@link BlueTeleOp}). The same file in all
 * three robot code sets; the robot's shooters come from {@link RobotConfig}.
 *
 * AUTOMATIC: every flywheel spins the whole match at the speed for its distance to the
 * goal. Turrets (if the robot has them) keep pointing at the goal, using the Limelight
 * pose when the goal tag is in view and odometry otherwise. Without turrets, hold LT to
 * turn the robot onto the goal before shooting.
 *
 * GAMEPAD 1 (driver) — same sticks and buttons as qual1main.java
 *   left stick         drive forward/back and strafe (robot-centric)
 *   right stick X      turn
 *   X                  toggle precise (slow) mode
 *   right bumper       collect: intake motor + both servos inward
 *   right trigger      feed: intake + servos + ramp carry balls up to the stoppers (does NOT open them)
 *   B (hold)           open every stopper now (no flywheel-speed or aim check); release = closed
 *   left bumper        eject: intake, servos and ramp run backward, stoppers closed
 *   left trigger       turn the robot onto the goal (AprilTag, odometry fallback)
 *   A (hold)           auto-chase balls with the Limelight until full; release to take back over
 *
 * GAMEPAD 2 (operator)
 *   Y                  snap odometry to our goal AprilTag pose (only while the robot is still)
 *   B                  turret tracking on/off (off = turrets straight ahead)
 *   dpad up / down     correct the ball count +1 / -1 (only with ball sensors)
 *   back               toggle the full-intake auto-stop
 */
public class BioBuzzTeleOp extends LinearOpMode {

    // ===== DRIVER FEEL =====
    private static final double PRECISE_SCALE = 0.35;
    private static final double STICK_DEADZONE = 0.05;

    // ===== RELOCALIZE =====
    private static final double STATIONARY_WINDOW_S = 0.3;
    private static final double STATIONARY_POS_TOL = 1.0;     // inches
    private static final double STATIONARY_HEADING_TOL_DEG = 2.0;

    private final boolean isRed;

    private Follower follower;
    private Intake intake;
    private Limelight limelight;
    private BallIntakeController ballChase;
    private Scorer scorer;

    private boolean precise = false, autoStop = true;
    private boolean prevX, prevY2, prevB2, prevUp2, prevDown2, prevBack2, prevA;
    private boolean wasFull = false;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private double avgLoopMs = 0;

    private Pose stationaryRef = null;
    private final ElapsedTime stationaryTimer = new ElapsedTime();
    private String lastFix = "none";

    public BioBuzzTeleOp(boolean isRed) {
        this.isRed = isRed;
    }

    @Override
    public void runOpMode() {
        // One bulk read per loop: MANUAL caching, cleared at the top of each loop.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.create(hardwareMap);
        follower.setPose(PoseStorage.currentPose != null ? PoseStorage.currentPose : FieldPositions.start(isRed));
        intake = new Intake(hardwareMap);
        limelight = new Limelight(hardwareMap);
        ballChase = new BallIntakeController(follower, limelight, intake);
        scorer = new Scorer(hardwareMap); // turrets zero here: they must face straight ahead

        telemetry.addLine((isRed ? "RED" : "BLUE") + " TeleOp — " + RobotConfig.NAME);
        telemetry.addData("Start pose", PoseStorage.currentPose != null ? "from auto" : "default start");
        telemetry.update();
        waitForStart();
        scorer.start();

        loopTimer.reset();
        stationaryTimer.reset();
        while (opModeIsActive()) {
            for (LynxModule hub : hubs)
                hub.clearBulkCache();
            double dt = loopTimer.seconds();
            loopTimer.reset();
            avgLoopMs = 0.9 * avgLoopMs + 0.1 * dt * 1000;

            limelight.update();
            intake.update();
            scorer.update(follower.pose(), limelight.localize(isRed), isRed);

            handleOperator();

            boolean chasing = gamepad1.a;
            if (chasing) {
                if (!prevA)
                    ballChase.begin();
                ballChase.update();
                scorer.holdFire();
            } else {
                if (prevA)
                    ballChase.end();
                drive();
                handleIntake();
            }
            prevA = chasing;

            if (intake.isFull() && !wasFull)
                gamepad1.rumble(300);
            wasFull = intake.isFull();

            follower.update();
            PoseStorage.currentPose = follower.pose();
            trackStationary();
            if (telemetryTimer.milliseconds() >= 100) {
                telemetryTimer.reset();
                sendTelemetry(chasing);
            }
        }

        ballChase.end();
        intake.stop();
        scorer.stop();
        follower.stop();
        follower.update();
    }

    /** qual1main.java's drive: raw sticks, X toggles precise mode. LT turns onto the goal. */
    private void drive() {
        if (gamepad1.x && !prevX)
            precise = !precise;
        prevX = gamepad1.x;
        double scale = precise ? PRECISE_SCALE : 1.0;

        double turn;
        if (gamepad1.left_trigger > 0.3) {
            Limelight.TagTarget tag = limelight.getTag(FieldPositions.goalTagId(isRed));
            turn = GoalAim.turnPower(follower.pose(), isRed, tag);
        } else {
            turn = -deadzone(gamepad1.right_stick_x) * scale;
        }
        // Pedro: forward, strafe (+ = left), turn (+ = counter-clockwise).
        follower.manual(-deadzone(gamepad1.left_stick_y) * scale, -deadzone(gamepad1.left_stick_x) * scale, turn);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
    }

    private void handleIntake() {
        // B opens the stoppers; right trigger only feeds. They are independent.
        if (gamepad1.right_trigger > 0.3) {
            intake.feed();
            scorer.ramp.start();
        } else if (gamepad1.right_bumper) {
            intake.collect();
            scorer.ramp.stop();
        } else if (gamepad1.left_bumper) {
            intake.eject();
            scorer.ramp.reverse();
        } else {
            intake.stop();
            scorer.ramp.stop();
        }
        if (gamepad1.b && !gamepad1.left_bumper)
            scorer.openStoppers();
        else
            scorer.closeStoppers();
    }

    private void handleOperator() {
        if (gamepad2.dpad_up && !prevUp2)
            intake.setCount(intake.getCount() + 1);
        if (gamepad2.dpad_down && !prevDown2)
            intake.setCount(intake.getCount() - 1);
        if (gamepad2.back && !prevBack2) {
            autoStop = !autoStop;
            intake.setAutoStopWhenFull(autoStop);
        }
        if (gamepad2.y && !prevY2)
            relocalize();
        if (gamepad2.b && !prevB2)
            scorer.setTracking(!scorer.isTracking());
        prevUp2 = gamepad2.dpad_up;
        prevDown2 = gamepad2.dpad_down;
        prevBack2 = gamepad2.back;
        prevY2 = gamepad2.y;
        prevB2 = gamepad2.b;
    }

    /** Snap odometry to the Limelight pose — only if the robot has been still (a moving fix lags). */
    private void relocalize() {
        if (stationaryTimer.seconds() < STATIONARY_WINDOW_S) {
            lastFix = "rejected: robot moving";
            gamepad2.rumble(400);
            return;
        }
        Pose fix = limelight.localize(isRed);
        if (fix == null) {
            lastFix = "rejected: no goal tag";
            gamepad2.rumbleBlips(1);
            return;
        }
        Pose before = follower.pose();
        follower.setPose(fix);
        lastFix = String.format("moved %.1fin", Math.hypot(fix.x() - before.x(), fix.y() - before.y()));
        gamepad2.rumbleBlips(2);
    }

    /** Restart the stationary timer whenever the robot moves beyond tolerance. */
    private void trackStationary() {
        Pose p = follower.pose();
        if (stationaryRef == null
                || Math.hypot(p.x() - stationaryRef.x(), p.y() - stationaryRef.y()) > STATIONARY_POS_TOL
                || Math.abs(Math.toDegrees(AlignmentCalculator.normalizeAngle(p.heading() - stationaryRef.heading()))) > STATIONARY_HEADING_TOL_DEG) {
            stationaryRef = p;
            stationaryTimer.reset();
        }
    }

    private void sendTelemetry(boolean chasing) {
        Pose p = follower.pose();
        telemetry.addData("Mode", chasing ? "BALL CHASE" : (precise ? "precise" : "normal"));
        if (chasing)
            telemetry.addData("Chase", ballChase.getTelemetry());
        telemetry.addData("Aim", "%s%s | robot aim err %.1f deg",
                scorer.isUsingVision() ? "VISION" : "odometry",
                scorer.hasTurrets() && !scorer.isTracking() ? " | turrets OFF" : "",
                GoalAim.errorDeg(p, isRed, limelight.getTag(FieldPositions.goalTagId(isRed))));
        for (ShooterModule m : scorer.modules) {
            telemetry.addData(m.label, m.getTelemetry());
            telemetry.addData(m.label + " stopper", m.getStopperTelemetry());
        }
        telemetry.addData("Intake", intake.getTelemetry());
        if (intake.hasSensors())
            telemetry.addData("Balls", "%d/%d%s", intake.getCount(), BallCounter.MAX_BALLS,
                    autoStop ? "" : "  (auto-stop OFF)");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Limelight", limelight.getTelemetry());
        telemetry.addData("Last fix", lastFix);
        telemetry.addData("Loop", "%.1f ms", avgLoopMs);
        telemetry.update();
    }
}
