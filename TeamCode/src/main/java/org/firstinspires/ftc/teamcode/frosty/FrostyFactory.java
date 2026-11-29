package org.firstinspires.ftc.teamcode.frosty;

import org.firstinspires.ftc.teamcode.frosty.collection.BallProjector;
import org.firstinspires.ftc.teamcode.frosty.collection.BallTracker;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionGeometry;
import org.firstinspires.ftc.teamcode.frosty.collection.TargetSelector;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Aim;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Camera;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Collect;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Feed;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Features;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Flywheel;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Hive;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Loc;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig.Vision;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Param;
import org.firstinspires.ftc.teamcode.frosty.core.PoseHistory;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.MeasurementGate;
import org.firstinspires.ftc.teamcode.frosty.localization.TagFieldMap;
import org.firstinspires.ftc.teamcode.frosty.localization.TagPoseSolver;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.shooting.FlywheelMonitor;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShootingAssist;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShotReadiness;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveStateEstimator;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * Builds every frosty component from {@link FrostyConfig}, and computes each feature's
 * BLOCKERS — the concrete reasons a feature must stay off. OpModes show these on the Driver
 * Station and log them, so "why didn't it do anything?" always has a written answer.
 * Pure Java (unit tested); no hardware here.
 */
public final class FrostyFactory {

    private FrostyFactory() {}

    // ------------------------------------------------------------------ blockers

    public static List<String> shootAssistBlockers(boolean hasCamera) {
        List<String> b = new ArrayList<>();
        if (!Features.SHOOT_ASSIST) b.add("Features.SHOOT_ASSIST is false");
        addUncalibrated(b, Flywheel.READY_SPEED, Flywheel.TOL_BELOW, Flywheel.TOL_ABOVE, Flywheel.HYST,
                Aim.ENTER_TOL, Aim.EXIT_TOL, Aim.KP, Aim.KS, Aim.MAX_TURN, Aim.DRIVER_OVERRIDE,
                Feed.READY_DWELL, Feed.MAX_FEED, Feed.SERVO_TRAVEL, Feed.ACQUIRE_TIMEOUT, Feed.ALIGN_TIMEOUT,
                Feed.RECOVER_TIMEOUT);
        if (hasCamera) {
            if (!Features.HIVE_VISION) b.add("Features.HIVE_VISION is false");
            addUncalibrated(b, Aim.TX_OFFSET);
            addUncalibrated(b, hiveParams());
        } else {
            b.add("no Limelight configured: no target observation");
            if (!Features.FEED_WITHOUT_HIVE_STATE) b.add("no camera: HIVE state cannot be observed, so feeding stays inhibited");
        }
        return b;
    }

    public static List<String> correctionBlockers(boolean hasCamera, TagFieldMap map) {
        List<String> b = new ArrayList<>();
        if (!Features.POSE_CORRECTION) b.add("Features.POSE_CORRECTION is false");
        if (!hasCamera) b.add("no Limelight configured");
        if (map.isEmpty()) b.add("TagFieldMap is unmeasured (no fixed tags in BIOBUZZ; HIVE tag poses per rest state needed)");
        if (!Loc.TAG_CONVENTION_VERIFIED) b.add("Limelight tag-space convention not verified");
        addUncalibrated(b, Loc.correctionParams());
        // The solver trusts the HIVE estimator's READY rest state, so HIVE vision must be valid too.
        if (!Features.HIVE_VISION) b.add("Features.HIVE_VISION is false (rest state not trusted)");
        addUncalibrated(b, hiveParams());
        return b;
    }

    /** Everything the HIVE-state estimator and the frame timing depend on. */
    static Param[] hiveParams() {
        return new Param[]{Hive.STABLE_FRAMES, Hive.STABLE_TIME, Hive.MOTION_RATE, Hive.TY_JUMP,
                Hive.ROBOT_TURN_LIMIT, Hive.UNKNOWN_AFTER, Hive.LOST_AFTER, Hive.MOVING_HOLD,
                Vision.MAX_FRAME_AGE, Vision.PIPELINE_SETTLE, Camera.TRANSPORT_LATENCY};
    }

    public static List<String> collectionBlockers(boolean hasCamera) {
        List<String> b = new ArrayList<>();
        if (!Features.ADAPTIVE_COLLECTION) b.add("Features.ADAPTIVE_COLLECTION is false");
        if (!Features.PEDRO_CONSTANTS_FILLED) b.add("pedro/Constants.java gains are 0 (team values not in repo)");
        if (!hasCamera) b.add("no Limelight configured: no ball detections");
        if (!Collect.CORRIDOR_VERIFIED) b.add("collection corridor not verified on a field");
        addUncalibrated(b, Camera.FORWARD, Camera.LEFT, Camera.HEIGHT, Camera.YAW, Camera.PITCH,
                Collect.MAX_RANGE, Collect.MIN_DEPRESSION, Collect.TRACK_GATE, Collect.TRACK_CONFIRM_HITS,
                Collect.TRACK_EXPIRE, Collect.FINAL_APPROACH, Collect.SERVO_KP_TURN, Collect.SERVO_FWD,
                Collect.COLLECT_TIME, Collect.TIME_BUDGET, Collect.PATH_TIMEOUT,
                Collect.VERIFY_TIME, Collect.SEARCH_TIMEOUT, Collect.MAX_RETRIES, Collect.SPEED_EST,
                Collect.TURN_EST, Collect.W_AGE, Collect.W_QUALITY, Collect.W_FAIL, Collect.SWITCH_MARGIN,
                Camera.TRANSPORT_LATENCY, Vision.PIPELINE_SETTLE, Vision.MIN_BALL_CONFIDENCE,
                FrostyConfig.Robot.LENGTH, FrostyConfig.Robot.WIDTH, FrostyConfig.Robot.INTAKE_FORWARD,
                FrostyConfig.Field.HIVE_KEEPOUT_MARGIN, Collect.POSE_STALE);
        return b;
    }

    /** The fixed-route baseline needs Pedro AND a measured route/corridor. */
    public static List<String> baselineBlockers() {
        List<String> b = new ArrayList<>();
        if (!Features.PEDRO_CONSTANTS_FILLED) b.add("pedro/Constants.java gains are 0 (team values not in repo)");
        if (!Collect.BASELINE_ROUTE_MEASURED) b.add("baseline route (Layout A) is a placeholder");
        if (!Collect.CORRIDOR_VERIFIED) b.add("collection corridor not verified on a field");
        addUncalibrated(b, Collect.TIME_BUDGET, Collect.PATH_TIMEOUT);
        return b;
    }

    private static void addUncalibrated(List<String> out, Param... ps) {
        for (String n : FrostyConfig.uncalibrated(ps)) out.add(n + " not calibrated");
    }

    public static void logBlockers(EventLog log, String feature, List<String> blockers, long now) {
        if (blockers.isEmpty()) {
            log.emit(LogEvent.of("feature", now).put("feature", feature).put("enabled", true));
            return;
        }
        log.emit(LogEvent.of("feature", now).put("feature", feature).put("enabled", false).put("blockers", blockers.size()));
        for (String s : blockers) log.emit(LogEvent.of("blocker", now).put("feature", feature).put("what", s));
    }

    // ------------------------------------------------------------------ Project 1

    public static HiveStateEstimator hiveEstimator(Alliance hive, EventLog log) {
        return new HiveStateEstimator(hive, new HiveStateEstimator.Thresholds((int) Hive.STABLE_FRAMES.value,
                Hive.STABLE_TIME.value, Hive.MOTION_RATE.value, Hive.TY_JUMP.value, Hive.ROBOT_TURN_LIMIT.value,
                Hive.UNKNOWN_AFTER.value, Hive.LOST_AFTER.value, Hive.MOVING_HOLD.value, Vision.MAX_FRAME_AGE.value,
                Aim.TX_OFFSET.value), log);
    }

    public static FlywheelMonitor flywheelMonitor(EventLog log) {
        return new FlywheelMonitor(Flywheel.READY_SPEED.value, Flywheel.TOL_BELOW.value, Flywheel.TOL_ABOVE.value,
                Flywheel.HYST.value, Flywheel.LAUNCH_DIP.value, Flywheel.LAUNCH_WINDOW.value, log);
    }

    public static ShootingAssist shootingAssist(EventLog log, String source, long now) {
        ShootingAssist.Tuning tu = new ShootingAssist.Tuning(Aim.KP.value, Aim.KS.value, Aim.MAX_TURN.value,
                Aim.ENTER_TOL.value, Aim.DRIVER_OVERRIDE.value, Feed.ACQUIRE_TIMEOUT.value, Feed.ALIGN_TIMEOUT.value,
                Feed.RECOVER_TIMEOUT.value, Feed.MAX_FEED.value, Feed.SERVO_TRAVEL.value);
        ShotReadiness r = new ShotReadiness(Aim.ENTER_TOL.value, Aim.EXIT_TOL.value, Feed.READY_DWELL.nanos(),
                Features.FEED_WITHOUT_HIVE_STATE);
        return new ShootingAssist(tu, r, log, source, now);
    }

    // ------------------------------------------------------------------ Project 3

    public static PoseHistory poseHistory() {
        return new PoseHistory((int) Loc.HISTORY_SAMPLES.value, 25 * MonoClock.NANOS_PER_MS);
    }

    public static TagPoseSolver tagSolver(TagFieldMap map) {
        return new TagPoseSolver(map, Camera.FORWARD.value, Camera.LEFT.value, Camera.HEIGHT.value);
    }

    public static LocalizationManager localization(LocalizationManager.Mode requested, List<String> blockers,
                                                   PoseHistory history, LocalizationManager.PoseIO io, EventLog log) {
        LocalizationManager.Mode mode = LocalizationManager.effectiveMode(requested, blockers);
        return new LocalizationManager(mode, history, new MeasurementGate(Loc.gateLimits()),
                new LocalizationManager.Gains(Loc.GAIN_XY.value, Loc.GAIN_HEADING.value, Loc.RELOC_STILL.value),
                io, log);
    }

    // ------------------------------------------------------------------ Project 2

    public static BallProjector ballProjector() {
        return new BallProjector(Camera.FORWARD.value, Camera.LEFT.value, Camera.HEIGHT.value, Camera.YAW.rad(),
                Camera.PITCH.rad(), Collect.MIN_DEPRESSION.value, Collect.MAX_RANGE.value);
    }

    public static BallTracker ballTracker(EventLog log) {
        return new BallTracker(Collect.TRACK_GATE.value, (int) Collect.TRACK_CONFIRM_HITS.value,
                Collect.TRACK_EXPIRE.value, (int) Collect.MAX_RETRIES.value, log);
    }

    public static CollectionGeometry collectionGeometry(boolean isRed) {
        return new CollectionGeometry(Collect.corridor(isRed), FrostyConfig.Field.HIVE_CENTER_X.value,
                FrostyConfig.Field.HIVE_CENTER_Y.value, FrostyConfig.Field.hiveKeepoutRadius(),
                FrostyConfig.Robot.radius(), FrostyConfig.Robot.INTAKE_FORWARD.value);
    }

    public static TargetSelector targetSelector(CollectionGeometry g) {
        return new TargetSelector(Collect.SPEED_EST.value, Collect.TURN_EST.value, Collect.W_AGE.value,
                Collect.W_QUALITY.value, Collect.W_FAIL.value, Collect.SWITCH_MARGIN.value, g);
    }

    public static final BallTracker.RadiusForClass RADIUS = new BallTracker.RadiusForClass() {
        @Override
        public double radiusIn(String className) {
            return Collect.radiusFor(className);
        }
    };
}
