package org.firstinspires.ftc.teamcode.singleshooter.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.singleshooter.PoseStorage;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.GoalAim;
import org.firstinspires.ftc.teamcode.singleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Intake;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Scorer;

/**
 * Blue Middle autonomous — fixed Pedro route: start → path1 → path2 → path3 → path4.
 * Mirrored copy of {@link RedMiddleAuto} (X = 144 - red X, heading = 180 - red heading).
 *
 * Efficiency (carried over from DECODE's competition autos):
 *   - AUTO bulk caching on every hub: one bulk read per loop instead of one per sensor.
 *   - All paths built once during init, from the pose fields directly — nothing is
 *     allocated or computed after START.
 *   - Paths are followed one at a time: drive, hold at the point for {@link #POINT_WAIT}
 *     seconds, then start the next. Per-point actions go in {@link #onReached}.
 *   - Telemetry throttled to 10 Hz (string formatting every loop slows the control loop).
 *   - Intake runs the whole route and auto-stops at {@link BallCounter#MAX_BALLS}.
 *   - Per-path stuck timeout and the end-of-auto limit so it never hangs.
 *   - Always ends parked: after the last step it drives to {@link #park}, and it leaves
 *     early whenever the time left is only just enough to get there from where it is.
 *   - finally: everything stopped (null-guarded) and the final pose saved for TeleOp.
 */
@Autonomous(name = "1S Blue Middle Auto", group = "Single Shooter", preselectTeleOp = "1S Blue TeleOp")
public class BlueMiddleAuto extends LinearOpMode {

    // ===== POSES (Pedro field coordinates, inches; headings in degrees) =====
    // Mirrored from RedMiddleAuto: X = 144 - red X, heading = 180 - red heading.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 8, 90);
    private final Pose path1 = poseFactory.of(53.4111, 10.5824, 247);
    private final Pose path1Control1 = poseFactory.of(65.913, 19.9639, 180);
    private final Pose point2 = poseFactory.of(79.4926, 114.6426, -75);
    private final Pose point3 = poseFactory.of(93.038, 131.1991, 73);
    private final Pose point4 = poseFactory.of(102.813, 124.75, -107);
    private final Pose point4Control1 = poseFactory.of(90.8019, 114.7333, 180);
    /** Park spot (any heading is legal). Mirrored from red (15.3, 105.9). */
    private final Pose park = poseFactory.of(128.7, 105.9, 180);

    // ===== TIMING (seconds) =====
    private static final double AUTO_LENGTH = 30.0;
    /** Wait at each point (holding position) before driving the next path. */
    private static final double POINT_WAIT = 2.0;
    /** A path that hasn't finished in this long is stuck; stop and treat the point as reached. */
    private static final double PATH_TIMEOUT = 5.0;
    private static final double TELEMETRY_INTERVAL_MS = 100;
    /** Park-time estimate: PARK_OVERHEAD + distance / PARK_SPEED. TODO(tune) once Pedro is tuned. */
    private static final double PARK_OVERHEAD = 1.0;
    private static final double PARK_SPEED = 30.0;       // in/s, conservative
    private static final double PARK_TIMEOUT = 5.0;

    /** Balls loaded in the robot before the match. TODO(rules): check the preload allowance. */
    private static final int PRELOAD_BALLS = 0;

    private Follower follower;
    private Intake intake;
    private Scorer scorer;
    private Limelight limelight;

    // ===== SCORING (single turret) =====
    private static final boolean IS_RED = false;
    /**
     * Shoot at the end of path 1..4? Every flywheel spins the whole route. At a shooting
     * point the robot shoots for SHOOT_TIME instead of waiting POINT_WAIT:
     *   - with turrets, each turret aims itself, so the robot shoots right where it stopped;
     *   - without a turret, the robot first drives a short line toward the hive while turning
     *     to face it (approachPath), then shoots. The fixed shooter can't hit the hive from
     *     the route's own heading, which is why the original autos missed.
     * Each stopper opens only when its shooter is at speed and on target.
     * TODO(strategy): set false at points that should only collect.
     */
    private static final boolean[] SHOOT_AT = {true, true, true, true};
    /** Seconds spent shooting at a shooting point. */
    private static final double SHOOT_TIME = 2.0;
    /** No turret: how far the approach path moves toward the hive, inches. TODO(tune) */
    private static final double APPROACH_DISTANCE = 8.0;
    /** No turret: never drive closer to the hive than this, inches. */
    private static final double MIN_HIVE_DISTANCE = 30.0;
    private static final double APPROACH_TIMEOUT = 2.0;
    /** No turret: shoot anyway if the robot isn't aimed by this time into SHOOT_TIME. */
    private static final double AIM_TIMEOUT = 1.0;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    /** Times the current path, then the wait at its end point. */
    private final ElapsedTime legTimer = new ElapsedTime();
    private final ElapsedTime parkTimer = new ElapsedTime();
    private boolean parking = false, parked = false;
    private Path[] legs;
    private int leg = 0;               // index of the path being driven / waited at
    /** What the robot is doing at the current leg. */
    private enum Step { DRIVING, APPROACHING, SHOOTING, WAITING }
    private Step step = Step.DRIVING;

    // ===== PATHS =====

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).linear(path1, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        // Exactly 180° turn: linear() picks clockwise on a tie, same as red, which would NOT
        // be a mirror. Force counter-clockwise (73° -> 253°) so it mirrors red's clockwise turn.
        return Paths.curve(point3, point4Control1, point4)
                .heading((curve, t) -> point3.heading() + t * Math.PI);
    }

    @Override
    public void runOpMode() {
        try {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

            follower = Constants.create(hardwareMap);
            intake = new Intake(hardwareMap);
            scorer = new Scorer(hardwareMap); // turrets zero here: they must face straight ahead
            limelight = new Limelight(hardwareMap); // AprilTag pipeline: aims the shooters

            follower.setPose(start);
            intake.setCount(PRELOAD_BALLS);

            // Built once here — no path math after START.
            legs = new Path[]{path1(), path2(), path3(), path4()};

            telemetry.setMsTransmissionInterval(50);
            telemetry.addLine("BLUE MIDDLE Auto — ready");
            telemetry.addData("Start", start);
            telemetry.update();

            waitForStart();
            if (isStopRequested())
                return;

            matchTimer.reset();
            scorer.start();
            intake.collect();
            follower.follow(legs[0]);
            legTimer.reset();

            while (opModeIsActive() && matchTimer.seconds() < AUTO_LENGTH) {
                limelight.update();
                intake.update();
                scorer.update(follower.pose(), limelight.localize(IS_RED), IS_RED);

                if (!parking && matchTimer.seconds() > AUTO_LENGTH - parkTimeNeeded())
                    startPark(); // out of time — park now, wherever the route is
                if (parking)
                    updatePark();
                else
                    updateRoute();

                follower.update();
                PoseStorage.currentPose = follower.pose();

                if (telemetryTimer.milliseconds() >= TELEMETRY_INTERVAL_MS) {
                    telemetryTimer.reset();
                    sendTelemetry();
                }
            }
        } finally {
            stopAll();
            // Null-guarded: if init threw, an NPE here would hide the real error.
            if (follower != null)
                PoseStorage.currentPose = follower.pose();
        }
    }

    /** Drive a path → hold at its end point for POINT_WAIT → next path. */
    private void updateRoute() {
        if (leg >= legs.length)
            return; // route finished; follower keeps holding the last point

        switch (step) {
            case DRIVING:
                boolean arrived = !follower.following();
                if (!arrived && legTimer.seconds() > PATH_TIMEOUT) {
                    follower.hold(follower.pose()); // stuck — stop where we are
                    arrived = true;
                }
                if (arrived) {
                    onReached(leg + 1);
                    legTimer.reset();
                    if (!SHOOT_AT[leg]) {
                        step = Step.WAITING;
                    } else if (scorer.hasTurrets()) {
                        step = Step.SHOOTING;   // turrets aim themselves
                    } else {
                        follower.follow(approachPath(follower.pose()));
                        step = Step.APPROACHING;
                    }
                }
                break;
            case APPROACHING:
                if (!follower.following() || legTimer.seconds() > APPROACH_TIMEOUT) {
                    legTimer.reset();
                    step = Step.SHOOTING;
                }
                break;
            case SHOOTING:
                intake.feed();
                if (scorer.hasTurrets() || robotAimed() || legTimer.seconds() > AIM_TIMEOUT)
                    scorer.fire();      // each stopper still waits for its own shooter
                else
                    scorer.holdFire();  // still settling onto the hive
                if (legTimer.seconds() >= SHOOT_TIME) {
                    scorer.holdFire();
                    intake.collect();
                    nextLeg();
                }
                break;
            case WAITING:
                if (legTimer.seconds() >= POINT_WAIT)
                    nextLeg();
                break;
        }
    }

    private void nextLeg() {
        step = Step.DRIVING;
        leg++;
        if (leg < legs.length) {
            follower.follow(legs[leg]);
            legTimer.reset();
        } else {
            startPark();
        }
    }

    /**
     * No turret: a short straight drive toward the hive that ends facing it (the robot
     * turns up to 180 deg along the way), so the fixed shooter points at the goal.
     */
    private Path approachPath(Pose from) {
        Pose goal = FieldPositions.goal(IS_RED);
        double bearing = Math.atan2(goal.y() - from.y(), goal.x() - from.x());
        double toHive = Math.hypot(goal.x() - from.x(), goal.y() - from.y());
        double move = Math.max(1.0, Math.min(APPROACH_DISTANCE, toHive - MIN_HIVE_DISTANCE));
        Pose to = new Pose(from.x() + move * Math.cos(bearing), from.y() + move * Math.sin(bearing), bearing);
        return Paths.line(from, to).linear(from, to);
    }

    /** No turret: robot heading on the hive (goal AprilTag if visible, else odometry). */
    private boolean robotAimed() {
        return GoalAim.isAligned(follower.pose(), IS_RED, limelight.getTag(FieldPositions.goalTagId(IS_RED)));
    }

    /**
     * Called once when the robot reaches the end of each path (1-4), at the start of
     * its POINT_WAIT hold. TODO: add this route's mechanism actions per point.
     */
    private void onReached(int leg) {
        switch (leg) {
            case 1: // path1
            case 2: // point2
            case 3: // point3
                break;
            case 4: // point4 — parks after this wait
                intake.stop();
                break;
        }
    }

    // ===== Park =====

    /** Seconds needed to drive from here to the park spot, with margin. */
    private double parkTimeNeeded() {
        Pose p = follower.pose();
        return PARK_OVERHEAD + Math.hypot(park.x() - p.x(), park.y() - p.y()) / PARK_SPEED;
    }

    /** Straight line to the park spot, keeping the current heading (any angle is fine; no turn is fastest). */
    private void startPark() {
        scorer.holdFire();
        Pose from = follower.pose();
        follower.follow(Paths.line(from, park).constant(from.heading()));
        parkTimer.reset();
        parking = true;
    }

    private void updatePark() {
        if (parked)
            return; // follower holds the park spot
        if (!follower.following() || parkTimer.seconds() > PARK_TIMEOUT)
            parked = true;
    }

    private void stopAll() {
        // Runs from finally, where hardware may have failed to init.
        if (follower != null) {
            follower.stop();
            follower.update();
        }
        if (intake != null)
            intake.stop();
        if (scorer != null)
            scorer.stop();
    }

    private void sendTelemetry() {
        Pose p = follower.pose();
        if (parking)
            telemetry.addData("Park", parked ? "parked" : String.format("driving (%.1fs)", parkTimer.seconds()));
        else if (leg >= legs.length)
            telemetry.addData("Route", "done");
        else
            telemetry.addData("Route", "path %d/%d %s (%.1fs)", leg + 1, legs.length,
                    step, legTimer.seconds());
        telemetry.addData("Time", "%.1fs", matchTimer.seconds());
        telemetry.addData("Balls", "%d/%d", intake.getCount(), BallCounter.MAX_BALLS);
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        for (ShooterModule m : scorer.modules)
            telemetry.addData(m.label, m.getTelemetry());
        telemetry.update();
    }
}
