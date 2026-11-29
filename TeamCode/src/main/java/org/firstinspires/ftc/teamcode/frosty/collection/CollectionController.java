package org.firstinspires.ftc.teamcode.frosty.collection;

import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;

/**
 * Project 2 state machine: detect -> select -> approach (Pedro path) -> final approach
 * (vision-guided) -> collect -> verify -> retry/abandon, inside a time budget.
 * <pre>
 *  IDLE -start-> SEARCH -eligible track-> SELECT -far-> APPROACH -close/path done-> FINAL
 *                  ^  \--timeout--> DONE       \--close--------------------------->  |
 *                  |                                                                  v
 *                  +--- target lost / replan / stale pose ---  ... <-- VERIFY <-- COLLECT
 *  Any state -cancel-> CANCELLED ; budget used -> DONE ; failures past retry limit -> track abandoned
 * </pre>
 * WHAT PEDRO DOES vs WHAT WE DO: Pedro follows a straight path to the approach pose we choose
 * and holds/stops on request ({@link NavigationPort}). Perception, tracking, target choice,
 * the corridor check, the vision-guided final approach, acquisition verification and recovery
 * are ours.
 * <p>
 * ONE DRIVETRAIN COMMANDER: in APPROACH only {@code nav.follow} is active; every other state
 * calls {@code nav.manual} or {@code nav.stop}, which ends any path (Pedro's follower is
 * either following or manual, never both). The OpMode gives this controller sole drive
 * ownership through the ActuatorArbiter.
 * <p>
 * ACQUISITION MODES: CONFIRMED needs an intake sensor ({@link AcquisitionConfirmer}). Frosty
 * has none, so it runs UNVERIFIED: attempts are made and logged as "attempted, acquisition
 * NOT verified", and nothing is ever counted as collected.
 */
public final class CollectionController implements LocalizationManager.CorrectionListener {

    public enum State { IDLE, SEARCH, SELECT, APPROACH, FINAL, COLLECT, VERIFY, DONE, CANCELLED }

    public enum Mode { CONFIRMED, UNVERIFIED }

    /** Drivetrain commands, implemented over Pedro's Follower in hw.PedroNavigation. */
    public interface NavigationPort {
        /** Start a straight path from -> to (heading interpolated). Ends any manual drive. */
        void follow(Pose2d from, Pose2d to);

        boolean following();

        /** Robot-centric powers (+fwd, +left, +CCW). Ends any path. */
        void manual(double forward, double strafe, double turn);

        /** Stop and hold still. Ends any path. */
        void stop();
    }

    /** Thresholds and timings (FrostyConfig.Collect). */
    public static final class Limits {
        public final double timeBudgetMs, searchTimeoutMs, pathTimeoutMs, collectMs, verifyMs;
        public final double finalApproachIn, servoKpTurn, servoFwd, replanIn;
        public final int maxPickups;

        public Limits(double timeBudgetMs, double searchTimeoutMs, double pathTimeoutMs, double collectMs,
                      double verifyMs, double finalApproachIn, double servoKpTurn, double servoFwd,
                      double replanIn, int maxPickups) {
            this.timeBudgetMs = timeBudgetMs;
            this.searchTimeoutMs = searchTimeoutMs;
            this.pathTimeoutMs = pathTimeoutMs;
            this.collectMs = collectMs;
            this.verifyMs = verifyMs;
            this.finalApproachIn = finalApproachIn;
            this.servoKpTurn = servoKpTurn;
            this.servoFwd = servoFwd;
            this.replanIn = replanIn;
            this.maxPickups = maxPickups;
        }
    }

    /** What the OpMode must do this loop besides driving (the controller drives via the port). */
    public static final class Output {
        public final State state;
        public final boolean intakeOn;
        public final boolean wantBallPipeline;

        Output(State state, boolean intakeOn, boolean wantBallPipeline) {
            this.state = state;
            this.intakeOn = intakeOn;
            this.wantBallPipeline = wantBallPipeline;
        }
    }

    private static final double MAX_SERVO_BEARING_DEG = 25;
    private static final long RESELECT_PERIOD_NANOS = 250 * MonoClock.NANOS_PER_MS;

    private final BallTracker tracker;
    private final TargetSelector selector;
    private final CollectionGeometry geom;
    private final AcquisitionConfirmer confirmer;
    private final NavigationPort nav;
    private final Limits lim;
    private final EventLog log;
    private final Mode mode;

    private State state = State.IDLE;
    private long stateSince, startedAt = Long.MIN_VALUE;
    private int target = -1;
    private int pathId = 0;
    private long lastReselect = Long.MIN_VALUE;
    private volatile boolean replanRequested = false;
    private boolean cancelRequested = false;
    private String cancelReason = "";
    private int confirmedPickups = 0, unverifiedAttempts = 0, failures = 0;
    private Pose2d lastPose = Pose2d.ZERO;

    public CollectionController(BallTracker tracker, TargetSelector selector, CollectionGeometry geom,
                                AcquisitionConfirmer confirmer, NavigationPort nav, Limits limits, EventLog log) {
        this.tracker = tracker;
        this.selector = selector;
        this.geom = geom;
        this.confirmer = confirmer;
        this.nav = nav;
        this.lim = limits;
        this.log = log;
        this.mode = confirmer.hasSensor() ? Mode.CONFIRMED : Mode.UNVERIFIED;
    }

    public void start(long now) {
        startedAt = now;
        log.emit(LogEvent.of("collect_start", now).put("mode", mode.name())
                .put("note", mode == Mode.UNVERIFIED ? "no intake sensor: acquisition cannot be confirmed" : "sensor confirmation"));
        to(State.SEARCH, "start", now);
    }

    /** Immediate, from any thread-safe caller in the loop (driver stop, OpMode stop). */
    public void cancel(String reason) {
        cancelRequested = true;
        cancelReason = reason;
    }

    @Override
    public void onCorrection(long nowNanos, double dx, double dy, double dHeading) {
        // Tracks were placed with the old pose: move them into the corrected frame first.
        tracker.shiftAll(dx, dy);
        if (Math.hypot(dx, dy) >= lim.replanIn && (state == State.APPROACH || state == State.FINAL)) {
            replanRequested = true;
        }
    }

    /**
     * @param pose      current (corrected) robot pose
     * @param poseFresh false when localization is stale/faulted; motion stops
     */
    public Output update(long now, Pose2d pose, boolean poseFresh) {
        tracker.expire(now);
        if (state == State.IDLE || state == State.DONE || state == State.CANCELLED)
            return out(false);
        if (cancelRequested) {
            nav.stop();
            to(State.CANCELLED, "cancel: " + cancelReason, now);
            return out(false);
        }
        if (ms(now - startedAt) > lim.timeBudgetMs) {
            nav.stop();
            to(State.DONE, "time_budget_used", now);
            return out(false);
        }
        boolean moving = state == State.APPROACH || state == State.FINAL || state == State.COLLECT;
        if (moving && !poseFresh) {
            nav.stop();
            to(State.SEARCH, "stale_pose: stopped instead of continuing", now);
            return out(false);
        }
        double inState = ms(now - stateSince);
        switch (state) {
            case SEARCH: return search(now, pose, inState);
            case SELECT: return selectAndPlan(now, pose);
            case APPROACH: return approach(now, pose, inState);
            case FINAL: return finalApproach(now, pose);
            case COLLECT: lastPose = pose; return collect(now, inState);
            case VERIFY: return verify(now, inState);
            default:
                nav.stop();
                return out(false);
        }
    }

    private Output search(long now, Pose2d pose, double inState) {
        nav.stop();
        if (!poseOk(pose)) return out(false);
        TargetSelector.Selection s = selector.select(pose, tracker, -1, now);
        if (s.trackId >= 0) {
            to(State.SELECT, "eligible track " + s.trackId, now);
        } else if (inState > lim.searchTimeoutMs) {
            to(State.DONE, "no_eligible_targets_within_search_timeout", now);
        }
        return out(false);
    }

    private Output selectAndPlan(long now, Pose2d pose) {
        TargetSelector.Selection s = selector.select(pose, tracker, target, now);
        logSelection(s, now);
        if (s.trackId < 0) {
            target = -1;
            to(State.SEARCH, "no eligible target", now);
            return out(false);
        }
        target = s.trackId;
        BallTracker.Track t = tracker.get(target);
        Pose2d ap = geom.approachPose(pose, t.x(), t.y());
        if (Math.hypot(t.x() - pose.x, t.y() - pose.y) <= lim.finalApproachIn) {
            to(State.FINAL, "target within final-approach distance", now);
            return out(true);
        }
        pathId++;
        nav.follow(pose, ap);
        log.emit(LogEvent.of("collect_path", now).put("path", pathId).put("track", target)
                .put("from_x", pose.x).put("from_y", pose.y).put("from_h_deg", Math.toDegrees(pose.heading))
                .put("to_x", ap.x).put("to_y", ap.y).put("to_h_deg", Math.toDegrees(ap.heading)));
        lastReselect = now;
        to(State.APPROACH, "path " + pathId + " to track " + target, now);
        return out(false);
    }

    private Output approach(long now, Pose2d pose, double inState) {
        BallTracker.Track t = tracker.get(target);
        if (t == null || t.abandoned()) {
            nav.stop();
            to(State.SELECT, "target lost during approach", now);
            return out(false);
        }
        if (replanRequested) {
            replanRequested = false;
            nav.stop();
            to(State.SELECT, "replan: large localization correction", now);
            return out(false);
        }
        if (now - lastReselect >= RESELECT_PERIOD_NANOS) {
            lastReselect = now;
            TargetSelector.Selection s = selector.select(pose, tracker, target, now);
            if (s.trackId != target) {
                logSelection(s, now);
                nav.stop();
                to(State.SELECT, "selection " + s.decision, now);
                return out(false);
            }
        }
        double dist = Math.hypot(t.x() - pose.x, t.y() - pose.y);
        if (dist <= lim.finalApproachIn || !nav.following()) {
            to(State.FINAL, dist <= lim.finalApproachIn ? "close enough for vision approach" : "path complete", now);
            return out(true);
        }
        if (inState > lim.pathTimeoutMs) {
            nav.stop();
            fail("path_timeout", now);
            return out(false);
        }
        return out(false);
    }

    private Output finalApproach(long now, Pose2d pose) {
        BallTracker.Track t = tracker.get(target);
        if (ms(now - stateSince) > lim.pathTimeoutMs) {
            nav.stop();
            fail("final_approach_timeout", now);
            return out(true);
        }
        if (!geom.robotFits(pose.x, pose.y)) {
            nav.stop();
            fail("left_corridor_during_final_approach", now);
            return out(true);
        }
        if (replanRequested) {
            replanRequested = false;
            nav.stop();
            to(State.SELECT, "replan: large localization correction", now);
            return out(true);
        }
        if (t == null) {
            // Near the intake the ball leaves the camera's view, so losing it CLOSE is expected.
            nav.stop();
            to(State.SELECT, "target lost before reaching intake", now);
            return out(true);
        }
        double bearingDeg = Math.toDegrees(Angles.diff(Math.atan2(t.y() - pose.y, t.x() - pose.x), pose.heading));
        Pose2d mouth = pose.transform(new Pose2d(geom.intakeForward(), 0, 0));
        double toMouth = Math.hypot(t.x() - mouth.x, t.y() - mouth.y);
        if (toMouth <= 2.0) {
            confirmer.start();
            to(State.COLLECT, "intake at ball", now);
            return out(true);
        }
        double turn = Math.max(-0.4, Math.min(0.4, lim.servoKpTurn * bearingDeg));
        double fwd = Math.abs(bearingDeg) < MAX_SERVO_BEARING_DEG
                ? lim.servoFwd * Math.cos(Math.toRadians(bearingDeg)) : 0;
        nav.manual(fwd, 0, turn);
        return out(true);
    }

    private Output collect(long now, double inState) {
        AcquisitionConfirmer.Result r = confirmer.update(now);
        if (r == AcquisitionConfirmer.Result.CONFIRMED) return success(now);
        if (r == AcquisitionConfirmer.Result.BOUNCED) {
            nav.stop();
            fail("ball_bounced_out", now);
            return out(true);
        }
        if (inState >= lim.collectMs || !geom.robotFits(lastPose.x, lastPose.y)) {
            nav.stop();
            to(State.VERIFY, inState >= lim.collectMs ? "collect window over" : "corridor edge reached", now);
            return out(true);
        }
        nav.manual(lim.servoFwd * 0.5, 0, 0);   // creep through the ball with the intake running
        return out(true);
    }

    private Output verify(long now, double inState) {
        nav.stop();
        AcquisitionConfirmer.Result r = confirmer.update(now);
        if (r == AcquisitionConfirmer.Result.CONFIRMED) return success(now);
        if (r == AcquisitionConfirmer.Result.NO_SENSOR) {
            unverifiedAttempts++;
            log.emit(LogEvent.of("acq", now).put("track", target).put("result", "NOT_VERIFIED")
                    .put("note", "attempt complete; no intake sensor, so acquisition is unknown"));
            tracker.remove(target, "attempted_unverified", now);
            target = -1;
            if (unverifiedAttempts >= lim.maxPickups) to(State.DONE, "unverified attempt limit reached", now);
            else to(State.SELECT, "next target (unverified mode)", now);
            return out(true);
        }
        if (r == AcquisitionConfirmer.Result.BOUNCED) {
            fail("ball_bounced_out", now);
            return out(true);
        }
        if (inState >= lim.verifyMs) {
            fail("no_sensor_confirmation_in_time", now);
            return out(true);
        }
        return out(true);
    }

    private Output success(long now) {
        nav.stop();
        confirmedPickups++;
        log.emit(LogEvent.of("acq", now).put("track", target).put("result", "CONFIRMED")
                .put("pickups", confirmedPickups));
        tracker.remove(target, "collected", now);
        target = -1;
        if (confirmedPickups >= lim.maxPickups) to(State.DONE, "pickup target reached", now);
        else to(State.SELECT, "next target", now);
        return out(true);
    }

    private void fail(String why, long now) {
        failures++;
        log.emit(LogEvent.of("acq", now).put("track", target).put("result", "FAILED").put("why", why));
        tracker.markFailed(target, now);
        BallTracker.Track t = tracker.get(target);
        if (t != null && t.abandoned()) target = -1;
        to(State.SELECT, (t != null && t.abandoned() ? "abandon after retries: " : "retry: ") + why, now);
    }

    private void logSelection(TargetSelector.Selection s, long now) {
        LogEvent e = LogEvent.of("collect_select", now).put("track", s.trackId).put("decision", s.decision)
                .put("candidates", s.considered.size());
        if (s.chosen != null)
            e.put("cost_s", s.chosen.cost).put("travel_s", s.chosen.travelS).put("age_pen", s.chosen.agePen)
                    .put("qual_pen", s.chosen.qualityPen).put("fail_pen", s.chosen.failPen);
        StringBuilder why = new StringBuilder();
        for (TargetSelector.Candidate c : s.considered)
            why.append(c.trackId).append(':').append(c.excluded == null
                    ? String.format(java.util.Locale.US, "%.2fs", c.cost) : c.excluded).append(' ');
        log.emit(e.put("all", why.toString().trim()));
    }

    private static boolean poseOk(Pose2d p) {
        return p != null && p.isFinite();
    }

    private void to(State next, String why, long now) {
        if (next == state) return;
        log.emit(LogEvent.of("collect_state", now).put("from", state.name()).put("to", next.name())
                .put("reason", why).put("track", target).put("path", pathId));
        state = next;
        stateSince = now;
        if (next != State.APPROACH && next != State.FINAL) replanRequested = false;   // never act on a stale request
    }

    private Output out(boolean intake) {
        boolean balls = state == State.SEARCH || state == State.SELECT || state == State.APPROACH || state == State.FINAL;
        return new Output(state, intake, balls);
    }

    public State state() { return state; }

    public Mode mode() { return mode; }

    public int confirmedPickups() { return confirmedPickups; }

    public int unverifiedAttempts() { return unverifiedAttempts; }

    public int failures() { return failures; }

    private static double ms(long nanos) {
        return nanos / (double) MonoClock.NANOS_PER_MS;
    }
}
