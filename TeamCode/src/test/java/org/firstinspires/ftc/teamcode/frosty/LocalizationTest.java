package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.core.PoseHistory;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager.Mode;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationReplay;
import org.firstinspires.ftc.teamcode.frosty.localization.MeasurementGate;
import org.firstinspires.ftc.teamcode.frosty.localization.MeasurementGate.Reason;
import org.firstinspires.ftc.teamcode.frosty.localization.TagFieldMap;
import org.firstinspires.ftc.teamcode.frosty.localization.TagPoseSolver;
import org.firstinspires.ftc.teamcode.frosty.localization.VisionPoseMeasurement;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonLine;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.Rigid3;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * Project 3 deterministic tests: frame conversion, camera mount, heading wraparound, delayed
 * measurements, duplicates, dropouts, outliers, correction propagation, replay.
 * EVERY pose, tag position and measurement here is SYNTHETIC — none of it is robot data.
 */
public class LocalizationTest {

    private static final double MS = 1_000_000;

    // Synthetic geometry: a tag 40 in up, tilted, facing roughly down-and-toward -X.
    private static final Rigid3 TAG34 = Rigid3.fromYpr(Math.PI, Math.toRadians(70), 0.1, 72, 72, 40);
    private static final Rigid3 CAM_ON_ROBOT = Rigid3.fromYpr(Math.toRadians(5), Math.toRadians(-25), 0, 6, 1, 10);
    private static final double CAM_FWD = 6, CAM_LEFT = 1, CAM_H = 10;

    private static final TagPoseSolver.HiveRestState RED_AUDIENCE_UP = new TagPoseSolver.HiveRestState() {
        @Override
        public CellSide upSide(Alliance hive) { return hive == Alliance.RED ? CellSide.AUDIENCE : null; }
    };

    private static MeasurementGate.Limits limits() {
        return new MeasurementGate.Limits(250, 1, 84, 3, 4, 20, 45, 6, 5, 48, 100, 9);
    }

    private static LocalizationManager.Gains gains(double xy) {
        return new LocalizationManager.Gains(xy, 0, 300);
    }

    /** Lens position in the tag frame that a robot at {@code robot} would observe. */
    private static double[] lensInTagFor(Pose2d robot, Rigid3 tagInField) {
        Rigid3 robot3 = Rigid3.fromYpr(robot.heading, 0, 0, robot.x, robot.y, 0);
        Rigid3 lensInTag = tagInField.inverse().compose(robot3).compose(CAM_ON_ROBOT);
        return new double[]{lensInTag.x, lensInTag.y, lensInTag.z};
    }

    private static VisionFrame tagFrame(long readNanos, double stamp, Pose2d robot, int... ids) {
        List<VisionFrame.TagSighting> tags = new ArrayList<>();
        for (int id : ids) tags.add(new VisionFrame.TagSighting(id, 0, 10, 1, lensInTagFor(robot, TAG34)));
        return new VisionFrame(0, 0, stamp, readNanos, 0, 0, 0, 0, tags, null);
    }

    private static TagPoseSolver solver(TagFieldMap map) {
        return new TagPoseSolver(map, CAM_FWD, CAM_LEFT, CAM_H);
    }

    private static VisionPoseMeasurement meas(long capture, double stamp, Pose2d p) {
        return new VisionPoseMeasurement(capture, capture, stamp, p, new int[]{34, 35}, 40, 0.5, 0.2, true);
    }

    // ------------------------------------------------------------ solver / frames

    @Test
    public void solverRecoversRobotPositionThroughMountAndTag() {
        TagFieldMap map = TagFieldMap.builder("synthetic").put(34, CellSide.AUDIENCE, TAG34).build();
        Pose2d truth = new Pose2d(40, 60, Math.toRadians(30));
        TagPoseSolver.Result r = solver(map).solve(tagFrame((long) (100 * MS), 1, truth, 34), RED_AUDIENCE_UP,
                truth.heading);
        assertNotNull(r.reason, r.measurement);
        assertEquals(truth.x, r.measurement.pose.x, 1e-6);
        assertEquals(truth.y, r.measurement.pose.y, 1e-6);
        assertEquals(0, r.measurement.zErrorIn, 1e-6);
        assertFalse("heading is not observed: position only", r.measurement.headingObservable);
    }

    @Test
    public void solverPositionIsCorrectNearHeadingSeamAndUsesOdometryHeading() {
        TagFieldMap map = TagFieldMap.builder("synthetic").put(34, CellSide.AUDIENCE, TAG34).build();
        Pose2d truth = new Pose2d(30, 70, Math.toRadians(179.5));
        VisionPoseMeasurement m = solver(map).solve(tagFrame(0, 1, truth, 34), RED_AUDIENCE_UP, truth.heading).measurement;
        assertEquals(30, m.pose.x, 1e-6);
        assertEquals(70, m.pose.y, 1e-6);
        assertEquals(truth.heading, m.pose.heading, 1e-12);
        assertEquals("no heading -> no measurement", "no_heading_at_capture",
                solver(map).solve(tagFrame(0, 2, truth, 34), RED_AUDIENCE_UP, Double.NaN).reason);
    }

    @Test
    public void solverRefusesMovingHiveUnmappedTagsAndNoTags() {
        TagFieldMap map = TagFieldMap.builder("synthetic").put(34, CellSide.AUDIENCE, TAG34).build();
        TagPoseSolver solver = solver(map);
        Pose2d p = new Pose2d(40, 60, 0);
        TagPoseSolver.HiveRestState moving = new TagPoseSolver.HiveRestState() {
            @Override
            public CellSide upSide(Alliance hive) { return null; }
        };
        assertEquals("hive_not_stable", solver.solve(tagFrame(0, 1, p, 34), moving, 0).reason);
        assertEquals("tag_not_in_map", solver.solve(tagFrame(0, 1, p, 35), RED_AUDIENCE_UP, 0).reason);
        assertEquals("no_tags", solver.solve(tagFrame(0, 1, p), RED_AUDIENCE_UP, 0).reason);
        assertTrue(TagFieldMap.unmeasured().isEmpty());
    }

    // ------------------------------------------------------------ gate

    @Test
    public void gateRejectsDuplicatesStaleFutureAndOutOfField() {
        MeasurementGate g = new MeasurementGate(limits());
        Pose2d pred = new Pose2d(40, 60, 0);
        long now = (long) (1000 * MS);
        assertEquals(Reason.ACCEPTED, g.evaluate(meas(now - (long) (50 * MS), 1, pred), pred, now, 0, 0, false).reason);
        assertEquals(Reason.DUPLICATE, g.evaluate(meas(now - (long) (50 * MS), 1, pred), pred, now, 0, 0, false).reason);
        assertEquals(Reason.STALE, g.evaluate(meas(now - (long) (300 * MS), 2, pred), pred, now, 0, 0, false).reason);
        assertEquals(Reason.FROM_FUTURE, g.evaluate(meas(now + 1, 3, pred), pred, now, 0, 0, false).reason);
        assertEquals(Reason.OUT_OF_FIELD, g.evaluate(meas(now, 4, new Pose2d(150, 60, 0)), pred, now, 0, 0, false).reason);
        assertEquals(Reason.NO_HISTORY, g.evaluate(meas(now, 5, pred), null, now, 0, 0, false).reason);
        assertEquals(Reason.MALFORMED, g.evaluate(null, pred, now, 0, 0, false).reason);
    }

    @Test
    public void gateRejectsMotionOutliersAndLimitsRate() {
        MeasurementGate g = new MeasurementGate(limits());
        Pose2d pred = new Pose2d(40, 60, 0);
        long now = (long) (1000 * MS);
        assertEquals(Reason.ROBOT_MOVING, g.evaluate(meas(now, 1, pred), pred, now, 25, 0, false).reason);
        assertEquals(Reason.ROBOT_TURNING, g.evaluate(meas(now, 2, pred), pred, now, 0, 60, false).reason);
        assertEquals(Reason.INNOVATION_TOO_LARGE,
                g.evaluate(meas(now, 3, new Pose2d(50, 60, 0)), pred, now, 0, 0, false).reason);
        assertEquals(Reason.ACCEPTED, g.evaluate(meas(now, 4, new Pose2d(42, 61, 0)), pred, now, 0, 0, false).reason);
        g.markApplied(now);
        assertEquals(Reason.RATE_LIMITED,
                g.evaluate(meas(now + (long) (50 * MS), 5, pred), pred, now + (long) (50 * MS), 0, 0, false).reason);
    }

    @Test
    public void headingInnovationWrapsAcrossSeam() {
        MeasurementGate g = new MeasurementGate(limits());
        Pose2d pred = new Pose2d(40, 60, Math.toRadians(179));
        MeasurementGate.Decision d = g.evaluate(meas(0, 1, new Pose2d(40, 60, Math.toRadians(-179))), pred, 0, 0, 0, false);
        assertEquals(Reason.ACCEPTED, d.reason);
        assertEquals(2.0, Math.toDegrees(d.innovHeading), 1e-9);
    }

    @Test
    public void largeErrorNeedsRelocalizationNotRoutineUpdate() {
        MeasurementGate g = new MeasurementGate(limits());
        Pose2d pred = new Pose2d(40, 60, 0);
        Pose2d far = new Pose2d(60, 60, 0);   // 20 in off
        assertEquals(Reason.INNOVATION_TOO_LARGE, g.evaluate(meas(0, 1, far), pred, 0, 0, 0, false).reason);
        assertEquals(Reason.ACCEPTED, g.evaluate(meas(0, 2, far), pred, 0, 0, 0, true).reason);
        assertEquals(Reason.RELOC_TOO_LARGE,
                g.evaluate(meas(0, 3, new Pose2d(100, 60, 0)), pred, 0, 0, 0, true).reason);
    }

    // ------------------------------------------------------------ manager

    private static final class RecordingIO implements LocalizationManager.PoseIO {
        final List<Pose2d> writes = new ArrayList<>();

        @Override
        public void setPose(Pose2d pose) { writes.add(pose); }
    }

    private static LocalizationManager manager(Mode mode, RecordingIO io, EventLog log, double gain) {
        return new LocalizationManager(mode, new PoseHistory(400, (long) (25 * MS)),
                new MeasurementGate(limits()), gains(gain), io, log);
    }

    @Test
    public void delayedMeasurementIsComparedAtCaptureTimeNotNow() {
        RecordingIO io = new RecordingIO();
        LocalizationManager mgr = manager(Mode.LOG_ONLY, io, new EventLog("t", 4096), 0.5);
        // Robot drives +x at 10 in/s (under the 20 in/s gate). SYNTHETIC trajectory.
        for (int k = 0; k <= 100; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(20 + 0.05 * k, 60, 0));
        long capture = (long) (400 * MS);              // odometry then said x = 24.0
        Pose2d seen = new Pose2d(24.0 + 1.0, 60, 0);   // camera says 1 in further
        MeasurementGate.Decision d = mgr.onMeasurement(meas(capture, 1, seen), (long) (500 * MS));
        assertEquals(Reason.ACCEPTED, d.reason);
        assertEquals(1.0, d.innovX, 1e-9);             // NOT 1.0 - 0.5 (the motion since capture)
        assertTrue("LOG_ONLY must not write the pose", io.writes.isEmpty());
    }

    @Test
    public void correctionPropagatesOnceAndIsNotDoubleApplied() {
        RecordingIO io = new RecordingIO();
        LocalizationManager mgr = manager(Mode.CORRECT, io, new EventLog("t", 4096), 0.5);
        final double[] heard = new double[1];
        mgr.addListener(new LocalizationManager.CorrectionListener() {
            @Override
            public void onCorrection(long t, double dx, double dy, double dh) { heard[0] += dx; }
        });
        for (int k = 0; k <= 100; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(30, 60, 0));
        // Truth is x = 32 (odometry 2 in short). First measurement captured at 400 ms.
        mgr.onMeasurement(meas((long) (400 * MS), 1, new Pose2d(32, 60, 0)), (long) (500 * MS));
        assertEquals(1, io.writes.size());
        assertEquals(31.0, io.writes.get(0).x, 1e-9);  // gain 0.5 * 2 in
        assertEquals(1.0, heard[0], 1e-9);
        // A second, OLDER-captured frame of the same truth arrives later: history was shifted,
        // so it sees only the remaining 1 in error.
        MeasurementGate.Decision d2 = mgr.onMeasurement(meas((long) (390 * MS), 2, new Pose2d(32, 60, 0)), (long) (620 * MS));
        assertEquals(1.0, d2.innovX, 1e-9);
    }

    @Test
    public void odometryOnlyIgnoresMeasurementsAndDropoutsKeepOdometry() {
        RecordingIO io = new RecordingIO();
        LocalizationManager mgr = manager(Mode.ODOMETRY_ONLY, io, new EventLog("t", 4096), 0.5);
        for (int k = 0; k <= 400; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(30 + 0.01 * k, 60, 0));
        assertNull(mgr.onMeasurement(meas((long) (1900 * MS), 1, new Pose2d(40, 60, 0)), (long) (2000 * MS)));
        assertTrue(io.writes.isEmpty());
        assertEquals(34.0, mgr.pose().x, 1e-9);        // pure odometry through a 2 s "dropout"
    }

    @Test
    public void relocalizationRequiresStillnessThenAppliesFully() {
        RecordingIO io = new RecordingIO();
        LocalizationManager mgr = manager(Mode.CORRECT, io, new EventLog("t", 4096), 0.3);
        for (int k = 0; k <= 20; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(40, 60, 0));
        mgr.requestRelocalize((long) (100 * MS));
        // still only ~100 ms so far -> routine path -> 20 in error rejected
        assertEquals(Reason.INNOVATION_TOO_LARGE,
                mgr.onMeasurement(meas((long) (100 * MS), 1, new Pose2d(60, 60, 0)), (long) (100 * MS)).reason);
        for (int k = 21; k <= 120; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(40, 60, 0));
        MeasurementGate.Decision d = mgr.onMeasurement(meas((long) (590 * MS), 2, new Pose2d(60, 60, 0)), (long) (600 * MS));
        assertEquals(Reason.ACCEPTED, d.reason);
        assertTrue(d.relocalization);
        assertEquals(60.0, io.writes.get(0).x, 1e-9);
        assertFalse(mgr.relocalizePending((long) (601 * MS)));
    }

    @Test
    public void correctModeIsDowngradedWhileBlocked() {
        assertEquals(Mode.LOG_ONLY, LocalizationManager.effectiveMode(Mode.CORRECT, Arrays.asList("camera.height")));
        assertEquals(Mode.CORRECT, LocalizationManager.effectiveMode(Mode.CORRECT, Collections.<String>emptyList()));
    }

    // ------------------------------------------------------------ replay

    @Test
    public void replayOfLogOnlyRunAppliesCorrectionsAndIsLabelled() {
        EventLog log = new EventLog("SYNTH-RUN", 8192);
        LocalizationManager mgr = manager(Mode.LOG_ONLY, new RecordingIO(), log, 0.5);
        for (int k = 0; k <= 100; k++) mgr.recordOdometry((long) (k * 5 * MS), new Pose2d(30, 60, 0));
        mgr.onMeasurement(meas((long) (400 * MS), 1, new Pose2d(32, 60, 0)), (long) (500 * MS));
        List<String> recorded = log.drainNow();

        List<String> out = LocalizationReplay.run(recorded, Mode.CORRECT, gains(0.5), limits(), 400);
        boolean sawApplied = false;
        for (String line : out) {
            Map<String, Object> e = JsonLine.parse(line);
            assertTrue(JsonLine.str(e, "run").startsWith("REPLAY-of-SYNTH-RUN"));
            if ("loc_decision".equals(JsonLine.str(e, "type")) && JsonLine.bool(e, "applied")) {
                sawApplied = true;
                assertEquals(1.0, JsonLine.num(e, "corr_x"), 1e-6);
            }
        }
        assertTrue(sawApplied);
    }

    @Test
    public void jsonLineParsesWhatLogEventWrites() {
        Map<String, Object> m = JsonLine.parse("{\"a\":1.5,\"b\":\"x\\\"y\",\"c\":[30,31],\"d\":null,\"e\":true}");
        assertEquals(1.5, JsonLine.num(m, "a"), 0);
        assertEquals("x\"y", JsonLine.str(m, "b"));
        assertEquals(2, ((List<?>) m.get("c")).size());
        assertTrue(Double.isNaN(JsonLine.num(m, "d")));
        assertTrue(JsonLine.bool(m, "e"));
    }
}
