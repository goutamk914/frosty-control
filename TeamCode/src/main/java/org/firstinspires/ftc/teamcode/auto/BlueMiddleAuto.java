package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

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
@Autonomous(name = "Blue Middle Auto", group = "Competition", preselectTeleOp = "Blue TeleOp")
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

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    /** Times the current path, then the wait at its end point. */
    private final ElapsedTime legTimer = new ElapsedTime();
    private final ElapsedTime parkTimer = new ElapsedTime();
    private boolean parking = false, parked = false;
    private Path[] legs;
    private int leg = 0;               // index of the path being driven / waited at
    private boolean waiting = false;   // true while holding at the end of legs[leg]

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
            intake.collect();
            follower.follow(legs[0]);
            legTimer.reset();

            while (opModeIsActive() && matchTimer.seconds() < AUTO_LENGTH) {
                intake.update();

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

        if (!waiting) {
            boolean arrived = !follower.following();
            if (!arrived && legTimer.seconds() > PATH_TIMEOUT) {
                follower.hold(follower.pose()); // stuck — stop where we are
                arrived = true;
            }
            if (arrived) {
                onReached(leg + 1);
                waiting = true;
                legTimer.reset();
            }
        } else if (legTimer.seconds() >= POINT_WAIT) {
            waiting = false;
            leg++;
            if (leg < legs.length) {
                follower.follow(legs[leg]);
                legTimer.reset();
            } else {
                startPark();
            }
        }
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
    }

    private void sendTelemetry() {
        Pose p = follower.pose();
        if (parking)
            telemetry.addData("Park", parked ? "parked" : String.format("driving (%.1fs)", parkTimer.seconds()));
        else if (leg >= legs.length)
            telemetry.addData("Route", "done");
        else
            telemetry.addData("Route", "path %d/%d %s (%.1fs)", leg + 1, legs.length,
                    waiting ? "waiting" : "driving", legTimer.seconds());
        telemetry.addData("Time", "%.1fs", matchTimer.seconds());
        telemetry.addData("Balls", "%d/%d", intake.getCount(), BallCounter.MAX_BALLS);
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }
}
