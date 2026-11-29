package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.AlignmentCalculator;
import org.firstinspires.ftc.teamcode.FieldPositions;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.BallIntakeController;
import org.firstinspires.ftc.teamcode.subsystems.GoalAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;

import java.util.List;

/**
 * BioBuzz TeleOp for Team Absolute Zero (shared by {@link RedTeleOp} / {@link BlueTeleOp}).
 *
 * GAMEPAD 1 (driver)
 *   left stick         drive (robot-centric)
 *   right stick X      turn (shaped: deadzone + curve + slew limit)
 *   right bumper       collect (auto-stops at 4 balls)
 *   left bumper        eject
 *   right trigger      feed: run the intake toward the stopper (does NOT open it)
 *   B (hold)           open the stopper (FIRE); release = HOLD. Independent of the intake
 *   left trigger       aim at the goal (AprilTag, odometry fallback) — still translate with left stick
 *   A (hold)           auto-chase balls with the Limelight (ball pipeline) until full; release to take back over
 *   X                  toggle precise (slow) mode
 *
 * GAMEPAD 2 (operator)
 *   Y                  snap odometry to our goal AprilTag pose (only while the robot is still)
 *   dpad up / down     correct the ball count +1 / -1
 *   back               toggle the 4-ball auto-stop (override if a sensor misbehaves)
 *
 * Telemetry goes to both the Driver Station and Panels (http://192.168.43.1:8001).
 *
 * Ported from DECODE's DecodeTeleOp: same bulk-read pattern, turn shaping, and
 * stationary-only relocalization, rewritten for Pedro 3.0.
 */
public class BioBuzzTeleOp extends LinearOpMode {

    // ===== DRIVER FEEL (safe to tune on the field) =====
    private static final double TURN_SCALE = 0.6;
    private static final double TURN_EXP = 2.0;
    private static final double TURN_DEADZONE = 0.05;
    /** Max change in turn power per second — smooths jerky stick input. */
    private static final double TURN_SLEW_PER_SEC = 4.0;
    private static final double PRECISE_SCALE = 0.35;

    // ===== RELOCALIZE =====
    private static final double STATIONARY_WINDOW_S = 0.3;
    private static final double STATIONARY_POS_TOL = 1.0;     // inches
    private static final double STATIONARY_HEADING_TOL_DEG = 2.0;

    private final boolean isRed;

    private Follower follower;
    private Intake intake;
    private Limelight limelight;
    private Stopper stopper;
    private BallIntakeController ballChase;

    private boolean precise = false, autoStop = true;
    private boolean prevX, prevY2, prevUp2, prevDown2, prevBack2, prevA;
    private boolean wasFull = false;

    private double lastTurn = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double avgLoopMs = 0;

    private Pose stationaryRef = null;
    private final ElapsedTime stationaryTimer = new ElapsedTime();
    private String lastFix = "none";

    public BioBuzzTeleOp(boolean isRed) {
        this.isRed = isRed;
    }

    @Override
    public void runOpMode() {
        // Every telemetry line below now shows on the Driver Station AND in Panels.
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // One bulk read per loop: MANUAL caching, cleared at the top of each loop.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.create(hardwareMap);
        follower.setPose(PoseStorage.currentPose != null ? PoseStorage.currentPose : FieldPositions.start(isRed));
        intake = new Intake(hardwareMap);
        limelight = new Limelight(hardwareMap);
        stopper = new Stopper(hardwareMap);   // servo only: B opens it, the intake is separate
        ballChase = new BallIntakeController(follower, limelight, intake);

        telemetry.addLine((isRed ? "RED" : "BLUE") + " BioBuzz TeleOp");
        telemetry.addData("Start pose", PoseStorage.currentPose != null ? "from auto" : "default start");
        telemetry.update();
        waitForStart();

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

            handleOperator();

            boolean chasing = gamepad1.a;
            if (chasing) {
                if (!prevA) {
                    stopper.hold();
                    ballChase.begin();
                }
                ballChase.update();
            } else {
                if (prevA)
                    ballChase.end();
                drive(dt);
                handleIntake();
            }
            prevA = chasing;

            if (intake.isFull() && !wasFull)
                gamepad1.rumble(300);
            wasFull = intake.isFull();

            follower.update();
            PoseStorage.currentPose = follower.pose();
            trackStationary();
            sendTelemetry(chasing);
        }

        ballChase.end();
        intake.stop();
        stopper.hold();
        follower.stop();
        follower.update();
    }

    private void drive(double dt) {
        if (gamepad1.x && !prevX)
            precise = !precise;
        prevX = gamepad1.x;
        double scale = precise ? PRECISE_SCALE : 1.0;

        double turn;
        if (gamepad1.left_trigger > 0.3) {
            Limelight.TagTarget tag = limelight.getTag(FieldPositions.goalTagId(isRed));
            turn = GoalAim.turnPower(follower.pose(), isRed, tag);
        } else {
            turn = shapeTurn(-gamepad1.right_stick_x) * scale;
        }
        // Slew-limit the turn command regardless of source.
        double maxStep = TURN_SLEW_PER_SEC * dt;
        turn = lastTurn + Math.max(-maxStep, Math.min(maxStep, turn - lastTurn));
        lastTurn = turn;

        follower.manual(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale, turn);
    }

    private static double shapeTurn(double raw) {
        if (Math.abs(raw) < TURN_DEADZONE)
            return 0;
        double norm = (Math.abs(raw) - TURN_DEADZONE) / (1 - TURN_DEADZONE);
        return Math.signum(raw) * Math.pow(norm, TURN_EXP) * TURN_SCALE;
    }

    private void handleIntake() {
        // B opens the stopper; right trigger only runs the intake. They are independent.
        if (gamepad1.b)
            stopper.shoot();
        else
            stopper.hold();

        if (gamepad1.right_trigger > 0.3)
            intake.feed();
        else if (gamepad1.right_bumper)
            intake.collect();
        else if (gamepad1.left_bumper)
            intake.eject();
        else
            intake.stop();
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
        prevUp2 = gamepad2.dpad_up;
        prevDown2 = gamepad2.dpad_down;
        prevBack2 = gamepad2.back;
        prevY2 = gamepad2.y;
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
        telemetry.addData("Balls", "%d/%d%s", intake.getCount(), BallCounter.MAX_BALLS,
                autoStop ? "" : "  (auto-stop OFF)");
        telemetry.addData("Mode", chasing ? "BALL CHASE" : (precise ? "precise" : "normal"));
        if (chasing)
            telemetry.addData("Chase", ballChase.getTelemetry());
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Goal", "%.0fin, aim err %.1f deg", FieldPositions.distanceToGoal(p, isRed),
                GoalAim.errorDeg(p, isRed, limelight.getTag(FieldPositions.goalTagId(isRed))));
        telemetry.addData("Limelight", limelight.getTelemetry());
        telemetry.addData("Intake", intake.getTelemetry());
        telemetry.addData("Stopper", stopper.getTelemetry());
        telemetry.addData("Last fix", lastFix);
        telemetry.addData("Loop", "%.1f ms", avgLoopMs);
        telemetry.update();
    }
}
