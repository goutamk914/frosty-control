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
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.GoalAim;
import org.firstinspires.ftc.teamcode.singleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.BallIntakeController;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Intake;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Scorer;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Limelight;

/**
 * Blue Left Left + Limelight ball search. Drives the Blue Left Left route
 * (start → path1 → path2 → path3 → path4 → path5, holding {@link #POINT_WAIT} s at each
 * point), then searches for balls with the Limelight (ball pipeline) and chases them
 * ({@link BallIntakeController}) until the intake holds {@link BallCounter#MAX_BALLS}
 * or auto ends. If a search turns up nothing, it starts another one.
 * Same structure as {@link BlueLeftLime1}; poses are as drawn (not mirrored).
 *
 * Efficiency (carried over from DECODE's competition autos):
 *   - AUTO bulk caching on every hub: one bulk read per loop instead of one per sensor.
 *   - All paths built once during init, from the pose fields directly — nothing is
 *     allocated or computed after START.
 *   - Paths are followed one at a time: drive, hold at the point for {@link #POINT_WAIT}
 *     seconds, then start the next. Per-point actions go in {@link #onReached}.
 *   - Telemetry throttled to 10 Hz (string formatting every loop slows the control loop).
 *   - Intake runs the whole route and auto-stops at {@link BallCounter#MAX_BALLS}.
 *   - Limelight switched to the ball pipeline during init and only polled while searching.
 *   - Per-path stuck timeout and the end-of-auto limit so it never hangs.
 *   - Always ends parked: after the last step it drives to {@link #park}, and it leaves
 *     early whenever the time left is only just enough to get there from where it is.
 *   - finally: everything stopped (null-guarded) and the final pose saved for TeleOp.
 */
@Autonomous(name = "1S Blue Left Left", group = "Single Shooter", preselectTeleOp = "1S Blue TeleOp")
public class BlueLeftLeft extends LinearOpMode {

    // ===== POSES (Pedro field coordinates, inches; headings in degrees) =====
    // As drawn for this route — not a mirror of a red auto.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(7.5231, 4.0315, 180);
    private final Pose point2 = poseFactory.of(45.4278, 132.2954, 78);
    private final Pose point3 = poseFactory.of(11.2454, 38.7852, 135);
    private final Pose point3Control1 = poseFactory.of(38.8704, 27.812, 0);
    private final Pose point4 = poseFactory.of(33.2991, 25.6787, 135);
    private final Pose point5 = poseFactory.of(15.6991, 91.4444, 135);
    /**
     * Park spot (any heading is legal). This route runs on the low-X side, so it parks at
     * (15.3, 105.9), just past point5. TODO(field): confirm against the BioBuzz field drawing.
     */
    private final Pose park = poseFactory.of(15.3, 105.9, 135);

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

    /**
     * Where the ball chase may drive: {minX, maxX, minY, maxY}, field inches. It won't push
     * the robot's body past these edges. TODO(field): set to the legal area for this route.
     */
    private static final double[] SEARCH_BOUNDS = {6, 72, 6, 138};

    /** Balls loaded in the robot before the match. TODO(rules): check the preload allowance. */
    private static final int PRELOAD_BALLS = 0;

    private Follower follower;
    private Intake intake;
    private Scorer scorer;

    // ===== SCORING (single turret) =====
    private static final boolean IS_RED = false;
    /**
     * Shoot at the end of path 1..5? Every flywheel spins the whole route. At a shooting
     * point the robot shoots for SHOOT_TIME instead of waiting POINT_WAIT:
     *   - with turrets, each turret aims itself, so the robot shoots right where it stopped;
     *   - without a turret, the robot first drives a short line toward the hive while turning
     *     to face it (approachPath), then shoots. The fixed shooter can't hit the hive from
     *     the route's own heading, which is why the original autos missed.
     * Each stopper opens only when its shooter is at speed and on target.
     * TODO(strategy): set false at points that should only collect.
     */
    private static final boolean[] SHOOT_AT = {true, true, true, true, true};
    /** Seconds spent shooting at a shooting point. */
    private static final double SHOOT_TIME = 2.0;
    /** No turret: how far the approach path moves toward the hive, inches. TODO(tune) */
    private static final double APPROACH_DISTANCE = 8.0;
    /** No turret: never drive closer to the hive than this, inches. */
    private static final double MIN_HIVE_DISTANCE = 30.0;
    private static final double APPROACH_TIMEOUT = 2.0;
    /** No turret: shoot anyway if the robot isn't aimed by this time into SHOOT_TIME. */
    private static final double AIM_TIMEOUT = 1.0;
    private Limelight limelight;
    private BallIntakeController ballChase;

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

    private enum Phase { ROUTE, SEARCH, DONE }
    private Phase phase = Phase.ROUTE;
    private int searches = 0;

    // ===== PATHS =====

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).linear(path1, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    @Override
    public void runOpMode() {
        try {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

            follower = Constants.create(hardwareMap);
            intake = new Intake(hardwareMap);
            scorer = new Scorer(hardwareMap); // turrets zero here: they must face straight ahead
            limelight = new Limelight(hardwareMap);
            // Stays on the AprilTag pipeline (aims the shooters) until the ball search starts.
            ballChase = new BallIntakeController(follower, limelight, intake);
            ballChase.setBounds(SEARCH_BOUNDS);

            follower.setPose(start);
            intake.setCount(PRELOAD_BALLS);

            // Built once here — no path math after START.
            legs = new Path[]{path1(), path2(), path3(), path4(), path5()};

            telemetry.setMsTransmissionInterval(50);
            telemetry.addLine("BLUE LEFT LEFT — ready");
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
                    startPark(); // out of time — park now, whatever we're doing
                if (parking)
                    updatePark();
                else if (phase == Phase.ROUTE)
                    updateRoute();
                else if (phase == Phase.SEARCH)
                    updateSearch();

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
            startSearch();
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

    // ===== Ball search =====

    private void startSearch() {
        searches++;
        ballChase.begin();
        phase = Phase.SEARCH;
    }

    /** Chase balls until full (then park); an empty search just starts another one. */
    private void updateSearch() {
        BallIntakeController.State s = ballChase.update();
        if (s == BallIntakeController.State.FULL) {
            startPark();
        } else if (s == BallIntakeController.State.GAVE_UP) {
            startSearch(); // nothing in view — keep turning and looking
        }
    }

    /**
     * Called once when the robot reaches the end of each path (1-5), at the start of
     * its POINT_WAIT hold. TODO: add this route's mechanism actions per point.
     */
    private void onReached(int leg) {
        switch (leg) {
            case 1: // path1
            case 2: // point2
            case 3: // point3
            case 4: // point4
                break;
            case 5: // point5 — ball search starts after this wait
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
        ballChase.end();       // stop chasing; camera no longer needed
        phase = Phase.DONE;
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
        if (ballChase != null)
            ballChase.end();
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
        if (phase == Phase.ROUTE)
            telemetry.addData("Route", "path %d/%d %s (%.1fs)", leg + 1, legs.length,
                    step, legTimer.seconds());
        else
            telemetry.addData("Search", "%s #%d | %s", phase, searches, ballChase.getTelemetry());
        if (parking)
            telemetry.addData("Park", parked ? "parked" : String.format("driving (%.1fs)", parkTimer.seconds()));
        telemetry.addData("Time", "%.1fs", matchTimer.seconds());
        telemetry.addData("Balls", "%d/%d", intake.getCount(), BallCounter.MAX_BALLS);
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        for (ShooterModule m : scorer.modules)
            telemetry.addData(m.label, m.getTelemetry());
        telemetry.update();
    }
}
