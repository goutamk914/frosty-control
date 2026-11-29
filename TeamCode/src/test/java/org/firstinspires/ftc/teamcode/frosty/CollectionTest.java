package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.collection.AcquisitionConfirmer;
import org.firstinspires.ftc.teamcode.frosty.collection.BallProjector;
import org.firstinspires.ftc.teamcode.frosty.collection.BallTracker;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionController;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionController.State;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionGeometry;
import org.firstinspires.ftc.teamcode.frosty.collection.TargetSelector;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonLine;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Project 2 tests: ground projection with ball height, tracking with capture-time poses,
 * duplicate frames, corridor geometry, selection hysteresis, sensor confirmation and the
 * recovery state machine. All positions, frames and sensor readings are SYNTHETIC.
 */
public class CollectionTest {

    private static final long MS = 1_000_000L;
    private static final double R = 1.4;          // POLLEN radius (manual 9.8: 2.8 in)
    private static final double CAM_H = 10;

    private static final BallTracker.RadiusForClass POLLEN = new BallTracker.RadiusForClass() {
        @Override
        public double radiusIn(String c) { return "pollen".equals(c) ? R : Double.NaN; }
    };

    /** Camera at robot center, level (pitch 0), 10 in high: easy inverse for synthetic frames. */
    private static BallProjector levelCam() {
        return new BallProjector(0, 0, CAM_H, 0, 0, 3, 72);
    }

    private static double stamp = 0;

    /** Synthetic ball frame: balls given as FIELD points, seen from robot pose `robot`. */
    private static VisionFrame ballFrame(long tMs, Pose2d robot, double[]... fieldPts) {
        List<VisionFrame.BallSighting> balls = new ArrayList<>();
        for (double[] p : fieldPts) {
            Pose2d rel = robot.relative(new Pose2d(p[0], p[1], 0));
            double ty = Math.toDegrees(Math.atan((R - CAM_H) / rel.x));
            double tx = -Math.toDegrees(Math.atan(rel.y / rel.x));
            balls.add(new VisionFrame.BallSighting(tx, ty, 1, "pollen", 0.8));
        }
        return new VisionFrame(1, 0, ++stamp, tMs * MS, 0, 0, 0, 0, null, balls);
    }

    private static CollectionGeometry geom() {
        // corridor 6..72 x 6..120, HIVE keep-out radius 35 at (72,72), robot radius 9, intake 9 in forward
        return new CollectionGeometry(new double[]{6, 72, 6, 120}, 72, 72, 35, 9, 9);
    }

    // ------------------------------------------------------------ projection

    @Test
    public void projectionAccountsForBallHeight() {
        BallProjector cam = new BallProjector(5, 0, CAM_H, 0, Math.toRadians(-30), 3, 72);
        BallProjector.Result r = cam.project(0, 0, R);
        assertTrue(r.ok);
        assertEquals(5 + (CAM_H - R) / Math.tan(Math.toRadians(30)), r.xRobot, 1e-9);
        assertEquals(0, r.yRobot, 1e-9);
        BallProjector.Result floor = cam.project(0, 0, 1e-6);   // treating the ball as on the floor
        assertTrue("ignoring ball height overestimates range", floor.xRobot > r.xRobot + 2);
    }

    @Test
    public void projectionSignsAndLimits() {
        BallProjector cam = new BallProjector(0, 0, CAM_H, 0, Math.toRadians(-20), 3, 72);
        assertTrue(cam.project(10, -5, R).yRobot < 0);            // tx right -> robot right (y < 0)
        assertEquals("ray_too_shallow", new BallProjector(0, 0, CAM_H, 0, 0, 3, 72).project(0, 1, R).reason);
        assertEquals("beyond_max_range", new BallProjector(0, 0, CAM_H, 0, 0, 3, 72).project(0, -4, R).reason);
        assertEquals("malformed", cam.project(Double.NaN, 0, R).reason);
    }

    // ------------------------------------------------------------ tracking

    @Test
    public void repeatedFrameDoesNotDuplicateOrInflate() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        Pose2d robot = new Pose2d(20, 20, 0);
        VisionFrame f = ballFrame(0, robot, new double[]{50, 25});
        for (int k = 0; k < 5; k++) tr.ingest(f, robot, levelCam(), POLLEN, k * MS);
        assertEquals(1, tr.tracks().size());
        assertEquals(1, tr.tracks().get(0).hits());
    }

    @Test
    public void twoBallsInOneFrameStayTwoTracks() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        Pose2d robot = new Pose2d(20, 20, 0);
        for (int k = 0; k < 3; k++)
            tr.ingest(ballFrame(k * 50, robot, new double[]{50, 25}, new double[]{50, 32}), robot, levelCam(), POLLEN, k * 50 * MS);
        assertEquals(2, tr.tracks().size());
        assertEquals(3, tr.tracks().get(0).hits());
        assertEquals(3, tr.tracks().get(1).hits());
    }

    @Test
    public void capturePoseKeepsFieldPositionStableWhileRobotMoves() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        for (int k = 0; k < 5; k++) {
            Pose2d robotAtCapture = new Pose2d(20 + 3 * k, 20, Math.toRadians(5 * k));
            tr.ingest(ballFrame(k * 50, robotAtCapture, new double[]{60, 30}), robotAtCapture, levelCam(), POLLEN, k * 50 * MS);
        }
        assertEquals(1, tr.tracks().size());
        assertEquals(60, tr.tracks().get(0).x(), 1e-6);
        assertEquals(30, tr.tracks().get(0).y(), 1e-6);
        assertEquals(0, tr.tracks().get(0).spreadIn(), 1e-6);
    }

    @Test
    public void unknownClassesAreDroppedAndStaleTracksExpire() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        Pose2d robot = new Pose2d(20, 20, 0);
        List<VisionFrame.BallSighting> b = new ArrayList<>();
        b.add(new VisionFrame.BallSighting(0, -10, 1, "nectar_red", 0.9));
        tr.ingest(new VisionFrame(1, 0, 999, 0, 0, 0, 0, 0, null, b), robot, levelCam(), POLLEN, 0);
        assertTrue(tr.tracks().isEmpty());
        tr.ingest(ballFrame(0, robot, new double[]{50, 25}), robot, levelCam(), POLLEN, 0);
        tr.expire(1400 * MS);
        assertEquals(1, tr.tracks().size());
        tr.expire(1600 * MS);
        assertTrue(tr.tracks().isEmpty());
    }

    @Test
    public void missingCapturePoseSkipsFrame() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        tr.ingest(ballFrame(0, new Pose2d(20, 20, 0), new double[]{50, 25}), null, levelCam(), POLLEN, 0);
        assertTrue(tr.tracks().isEmpty());
    }

    @Test
    public void repeatedFailuresAbandonTrack() {
        BallTracker tr = new BallTracker(6, 3, 1500, 2, EventLog.disabled());
        Pose2d robot = new Pose2d(20, 20, 0);
        tr.ingest(ballFrame(0, robot, new double[]{50, 25}), robot, levelCam(), POLLEN, 0);
        int id = tr.tracks().get(0).id;
        tr.markFailed(id, 0);
        tr.markFailed(id, 0);
        assertFalse(tr.get(id).abandoned());
        tr.markFailed(id, 0);
        assertTrue(tr.get(id).abandoned());
    }

    // ------------------------------------------------------------ geometry

    @Test
    public void corridorAndHiveKeepout() {
        CollectionGeometry g = geom();
        assertNull(g.infeasibility(new Pose2d(20, 20, 0), 50, 25));
        assertEquals("ball_outside_corridor", g.infeasibility(new Pose2d(20, 20, 0), 100, 25));
        assertEquals("ball_outside_corridor", g.infeasibility(new Pose2d(20, 20, 0), 60, 70));   // in keep-out
        Pose2d ap = g.approachPose(new Pose2d(20, 20, 0), 50, 20);
        assertEquals(41, ap.x, 1e-9);
        assertEquals(0, ap.heading, 1e-9);
        assertFalse(g.segmentClear(new Pose2d(20, 72, 0), new Pose2d(60, 110, 0)) && g.robotFits(60, 72));
    }

    // ------------------------------------------------------------ selection

    private static BallTracker trackerWith(Pose2d robot, double[]... balls) {
        BallTracker tr = new BallTracker(6, 3, 5000, 2, EventLog.disabled());
        for (int k = 0; k < 3; k++) tr.ingest(ballFrame(k * 50, robot, balls), robot, levelCam(), POLLEN, k * 50 * MS);
        return tr;
    }

    @Test
    public void selectsCheapestAndExplainsExclusions() {
        Pose2d robot = new Pose2d(20, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 22}, new double[]{60, 40}, new double[]{30, 115});
        TargetSelector sel = new TargetSelector(30, 180, 1, 1, 3, 0.75, geom());
        TargetSelector.Selection s = sel.select(robot, tr, -1, 150 * MS);
        assertEquals("initial", s.decision);
        assertEquals(tr.tracks().get(0).id, s.trackId);
        boolean sawExcluded = false;
        for (TargetSelector.Candidate c : s.considered) sawExcluded |= c.excluded != null;
        assertTrue("ball at y=115 needs an approach outside the corridor", sawExcluded);
    }

    @Test
    public void smallScoreChangesDoNotSwitchTarget() {
        Pose2d robot = new Pose2d(20, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20}, new double[]{48, 26});
        TargetSelector sel = new TargetSelector(30, 180, 1, 1, 3, 0.75, geom());
        int current = tr.tracks().get(0).id, other = tr.tracks().get(1).id;
        assertEquals("retained", sel.select(robot, tr, current, 150 * MS).decision);
        assertEquals(current, sel.select(robot, tr, current, 150 * MS).trackId);
        tr.markFailed(current, 150 * MS);    // +3 s penalty -> now clearly worse
        TargetSelector.Selection s = sel.select(robot, tr, current, 150 * MS);
        assertEquals("replaced", s.decision);
        assertEquals(other, s.trackId);
    }

    // ------------------------------------------------------------ confirmation

    private static final class FakeSensor implements AcquisitionConfirmer.Sensor {
        Boolean present = false;

        @Override
        public Boolean ballPresent() { return present; }
    }

    @Test
    public void confirmationNeedsDebounceAndHold() {
        FakeSensor s = new FakeSensor();
        AcquisitionConfirmer c = new AcquisitionConfirmer(60, 300, s);
        c.start();
        s.present = true;
        assertEquals(AcquisitionConfirmer.Result.PENDING, c.update(0));
        assertEquals(AcquisitionConfirmer.Result.PENDING, c.update(60 * MS));
        assertEquals(AcquisitionConfirmer.Result.PENDING, c.update(300 * MS));
        assertEquals(AcquisitionConfirmer.Result.CONFIRMED, c.update(360 * MS));
    }

    @Test
    public void ballThatBouncesOutIsRejected() {
        FakeSensor s = new FakeSensor();
        AcquisitionConfirmer c = new AcquisitionConfirmer(60, 300, s);
        c.start();
        s.present = true;
        c.update(0);
        c.update(80 * MS);
        s.present = false;
        assertEquals(AcquisitionConfirmer.Result.BOUNCED, c.update(150 * MS));
    }

    @Test
    public void glitchShorterThanDebounceIsIgnored() {
        FakeSensor s = new FakeSensor();
        AcquisitionConfirmer c = new AcquisitionConfirmer(60, 300, s);
        c.start();
        s.present = true;
        c.update(0);
        s.present = false;
        assertEquals(AcquisitionConfirmer.Result.PENDING, c.update(30 * MS));
    }

    @Test
    public void noSensorCanNeverConfirm() {
        AcquisitionConfirmer c = new AcquisitionConfirmer(60, 300, AcquisitionConfirmer.NONE);
        assertFalse(c.hasSensor());
        assertEquals(AcquisitionConfirmer.Result.NO_SENSOR, c.update(10_000 * MS));
    }

    // ------------------------------------------------------------ controller

    private static final class FakeNav implements CollectionController.NavigationPort {
        final List<String> calls = new ArrayList<>();
        boolean following = false;

        @Override
        public void follow(Pose2d from, Pose2d to) {
            calls.add("follow");
            following = true;
        }

        @Override
        public boolean following() { return following; }

        @Override
        public void manual(double f, double s, double t) {
            calls.add("manual");
            following = false;
        }

        @Override
        public void stop() {
            if (calls.isEmpty() || !"stop".equals(calls.get(calls.size() - 1))) calls.add("stop");
            following = false;
        }
    }

    private static CollectionController.Limits limits() {
        return new CollectionController.Limits(20000, 3000, 4000, 1200, 600, 18, 0.02, 0.3, 3.0, 4);
    }

    private static CollectionController controller(BallTracker tr, AcquisitionConfirmer.Sensor sensor,
                                                   FakeNav nav, EventLog log) {
        CollectionGeometry g = geom();
        return new CollectionController(tr, new TargetSelector(30, 180, 1, 1, 3, 0.75, g), g,
                new AcquisitionConfirmer(60, 300, sensor), nav, limits(), log);
    }

    @Test
    public void unverifiedModeAttemptsButNeverClaimsAcquisition() {
        Pose2d robot = new Pose2d(20, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20});
        FakeNav nav = new FakeNav();
        EventLog log = new EventLog("t", 8192);
        CollectionController c = controller(tr, AcquisitionConfirmer.NONE, nav, log);
        assertEquals(CollectionController.Mode.UNVERIFIED, c.mode());
        c.start(0);
        c.update(10 * MS, robot, true);                          // SEARCH -> SELECT
        c.update(20 * MS, robot, true);                          // SELECT -> APPROACH (path)
        assertEquals(State.APPROACH, c.state());
        assertTrue(nav.calls.contains("follow"));
        Pose2d near = new Pose2d(36, 20, 0);
        c.update(30 * MS, near, true);                           // within 18 in -> FINAL
        assertEquals(State.FINAL, c.state());
        c.update(40 * MS, near, true);
        assertTrue(nav.calls.contains("manual"));
        c.update(50 * MS, new Pose2d(41, 20, 0), true);          // mouth at ball -> COLLECT
        assertEquals(State.COLLECT, c.state());
        c.update(1300 * MS, new Pose2d(42, 20, 0), true);        // window over -> VERIFY
        c.update(1310 * MS, new Pose2d(42, 20, 0), true);        // NO_SENSOR -> unverified attempt
        assertEquals(0, c.confirmedPickups());
        assertEquals(1, c.unverifiedAttempts());
        boolean labelled = false;
        for (String line : log.drainNow()) {
            Map<String, Object> m = JsonLine.parse(line);
            if ("acq".equals(JsonLine.str(m, "type"))) labelled = "NOT_VERIFIED".equals(JsonLine.str(m, "result"));
        }
        assertTrue(labelled);
    }

    @Test
    public void sensorConfirmedPickupCounts() {
        Pose2d robot = new Pose2d(32, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20});
        FakeNav nav = new FakeNav();
        FakeSensor s = new FakeSensor();
        CollectionController c = controller(tr, s, nav, EventLog.disabled());
        assertEquals(CollectionController.Mode.CONFIRMED, c.mode());
        c.start(0);
        c.update(10 * MS, robot, true);
        c.update(20 * MS, robot, true);                          // close -> FINAL
        c.update(30 * MS, new Pose2d(41, 20, 0), true);          // COLLECT
        s.present = true;
        c.update(40 * MS, new Pose2d(41, 20, 0), true);
        c.update(110 * MS, new Pose2d(41, 20, 0), true);
        c.update(420 * MS, new Pose2d(41, 20, 0), true);
        assertEquals(1, c.confirmedPickups());
    }

    @Test
    public void cancelBudgetAndStalePoseStopTheRobot() {
        Pose2d robot = new Pose2d(20, 20, 0);
        FakeNav nav = new FakeNav();
        CollectionController c = controller(trackerWith(robot, new double[]{50, 20}), AcquisitionConfirmer.NONE, nav,
                EventLog.disabled());
        c.start(0);
        c.update(10 * MS, robot, true);
        c.update(20 * MS, robot, true);
        assertEquals(State.APPROACH, c.state());
        c.update(30 * MS, robot, false);                         // stale localization
        assertEquals(State.SEARCH, c.state());
        assertEquals("stop", nav.calls.get(nav.calls.size() - 1));
        c.cancel("driver");
        c.update(40 * MS, robot, true);
        assertEquals(State.CANCELLED, c.state());

        CollectionController d = controller(trackerWith(robot, new double[]{50, 20}), AcquisitionConfirmer.NONE,
                new FakeNav(), EventLog.disabled());
        d.start(0);
        d.update(20_001 * MS, robot, true);
        assertEquals(State.DONE, d.state());
    }

    @Test
    public void largeCorrectionForcesReplan() {
        Pose2d robot = new Pose2d(20, 20, 0);
        FakeNav nav = new FakeNav();
        CollectionController c = controller(trackerWith(robot, new double[]{50, 20}), AcquisitionConfirmer.NONE, nav,
                EventLog.disabled());
        c.start(0);
        c.update(10 * MS, robot, true);
        c.update(20 * MS, robot, true);
        c.onCorrection(25 * MS, 4, 0, 0);                        // 4 in >= 3 in threshold
        c.update(30 * MS, robot, true);
        assertEquals(State.SELECT, c.state());
    }

    @Test
    public void correctionShiftsTracksAndStaleReplanIsCleared() {
        Pose2d robot = new Pose2d(20, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20});
        CollectionController c = controller(tr, AcquisitionConfirmer.NONE, new FakeNav(), EventLog.disabled());
        double x0 = tr.tracks().get(0).x();
        c.onCorrection(0, 1.5, -1, 0);                         // small correction while IDLE
        assertEquals(x0 + 1.5, tr.tracks().get(0).x(), 1e-9);
        c.start(0);
        c.update(10 * MS, robot, true);
        assertEquals(State.SELECT, c.state());                  // not a replan: flag was never set
    }

    @Test
    public void finalApproachIsBoundedAndStaysInCorridor() {
        Pose2d robot = new Pose2d(32, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20});
        FakeNav nav = new FakeNav();
        CollectionController c = controller(tr, AcquisitionConfirmer.NONE, nav, EventLog.disabled());
        c.start(0);
        c.update(10 * MS, robot, true);
        c.update(20 * MS, robot, true);
        assertEquals(State.FINAL, c.state());
        c.update(30 * MS, new Pose2d(32, 2, 0), true);         // footprint outside corridor
        assertEquals(State.SELECT, c.state());
        assertEquals(1, c.failures());
    }

    @Test
    public void watchdogFlagsFrozenPoseOnlyWhileMoving() {
        org.firstinspires.ftc.teamcode.frosty.core.PoseWatchdog w =
                new org.firstinspires.ftc.teamcode.frosty.core.PoseWatchdog(300 * MS);
        Pose2d p = new Pose2d(10, 10, 0);
        w.update(0, p);
        w.update(400 * MS, p);
        assertTrue("still robot: same pose is fine", w.fresh(400 * MS, p, false));
        assertFalse("driving but frozen: stale", w.fresh(400 * MS, p, true));
        w.update(410 * MS, new Pose2d(10.1, 10, 0));
        assertTrue(w.fresh(410 * MS, new Pose2d(10.1, 10, 0), true));
    }

    @Test
    public void bouncedBallIsRetriedThenAbandoned() {
        Pose2d robot = new Pose2d(32, 20, 0);
        BallTracker tr = trackerWith(robot, new double[]{50, 20});
        FakeNav nav = new FakeNav();
        FakeSensor s = new FakeSensor();
        CollectionController c = controller(tr, s, nav, EventLog.disabled());
        int id = tr.tracks().get(0).id;
        c.start(0);
        long t = 10;
        for (int attempt = 0; attempt < 3; attempt++) {
            c.update(t * MS, robot, true); t += 10;                // SEARCH/SELECT
            c.update(t * MS, robot, true); t += 10;                // -> FINAL
            c.update(t * MS, new Pose2d(41, 20, 0), true); t += 10; // -> COLLECT
            s.present = true;
            c.update(t * MS, new Pose2d(41, 20, 0), true); t += 100;
            c.update(t * MS, new Pose2d(41, 20, 0), true); t += 10;
            s.present = false;                                     // bounced out
            c.update(t * MS, new Pose2d(41, 20, 0), true); t += 10;
            c.update(t * MS, new Pose2d(41, 20, 0), true); t += 10;
        }
        assertEquals(3, c.failures());
        assertNotNull(tr.get(id));
        assertTrue(tr.get(id).abandoned());
    }
}
