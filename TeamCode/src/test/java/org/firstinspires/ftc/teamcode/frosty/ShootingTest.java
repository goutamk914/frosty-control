package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonLine;
import org.firstinspires.ftc.teamcode.frosty.shooting.FlywheelMonitor;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShootingAssist;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShootingAssist.State;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShotReadiness;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShotReadiness.Inhibit;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveStateEstimator;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Project 1 tests: HIVE state from temporal evidence, flywheel readiness and launch dip,
 * feed permission, and the assist state machine. All frames and speeds are SYNTHETIC.
 */
public class ShootingTest {

    private static final long MS = 1_000_000L;

    // ------------------------------------------------------------ helpers

    private static HiveStateEstimator.Thresholds th() {
        // stable 5 frames & 200 ms; motion 20 deg/s or 4 deg jump; turn limit 90 dps;
        // unknown after 120 ms, lost after 600 ms, moving hold 400 ms, frame age 150 ms, tx offset 0
        return new HiveStateEstimator.Thresholds(5, 200, 20, 4, 90, 120, 600, 400, 150, 0);
    }

    private static double stamp = 0;

    /** A frame read at tMs (captured at the same time), with our red AUDIENCE cluster at (tx, ty). */
    private static VisionFrame frame(long tMs, double tx, double ty, int... ids) {
        List<VisionFrame.TagSighting> tags = new ArrayList<>();
        for (int id : ids) tags.add(new VisionFrame.TagSighting(id, tx, ty, 1, null));
        return new VisionFrame(0, 0, ++stamp, tMs * MS, 0, 0, 0, 0, tags, null);
    }

    private static final int[] RED_AUD = {34, 35, 36, 37};
    private static final int[] RED_FAR = {30, 31, 32, 33};

    /** Feed frames every 50 ms from t0 for n frames; returns last observation. */
    private static HiveObservation run(HiveStateEstimator e, long t0, int n, double tx, double ty, int[] ids) {
        HiveObservation o = null;
        for (int k = 0; k < n; k++) o = e.update(frame(t0 + 50L * k, tx, ty, ids), 0, (t0 + 50L * k) * MS);
        return o;
    }

    // ------------------------------------------------------------ HIVE state

    @Test
    public void consistentClusterBecomesReadyOnlyAfterFramesAndTime() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        HiveObservation o = run(e, 0, 4, 2, 15, RED_AUD);
        assertEquals(HiveObservation.State.UNKNOWN, o.state);          // 4 frames: still settling
        o = run(e, 200, 2, 2, 15, RED_AUD);
        assertEquals(HiveObservation.State.READY, o.state);
        assertEquals(CellSide.AUDIENCE, o.restingUpSide());
        assertEquals(-2.0, o.aimErrorAtCaptureDeg, 1e-9);              // tag right -> turn clockwise
        assertTrue(o.targetValid);
    }

    @Test
    public void briefDropoutIsUnknownNotATip() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        run(e, 0, 8, 0, 15, RED_AUD);                                    // READY by t=350
        HiveObservation o = e.update(null, 0, 510 * MS);                // 160 ms with no detection
        assertEquals(HiveObservation.State.UNKNOWN, o.state);
        assertTrue(o.evidence, o.evidence.contains("not assumed to be a tip"));
        assertFalse(o.targetValid);
        o = e.update(null, 0, 1000 * MS);
        assertEquals(HiveObservation.State.LOST, o.state);
    }

    @Test
    public void clusterChangeIsMovingThenReadyAgain() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        run(e, 0, 8, 0, 15, RED_AUD);
        HiveObservation o = e.update(frame(400, 0, 15, RED_FAR), 0, 400 * MS);
        assertEquals(HiveObservation.State.MOVING, o.state);
        assertTrue(o.evidence, o.evidence.contains("AUDIENCE->FAR"));
        assertNull(o.restingUpSide());
        o = run(e, 450, 6, 0, 15, RED_FAR);                             // t=450..700, hold ends at 800
        assertEquals(HiveObservation.State.MOVING, o.state);
        o = run(e, 750, 3, 0, 15, RED_FAR);                             // t=750..850, no frame gap
        assertEquals(HiveObservation.State.READY, o.state);
        assertEquals(CellSide.FAR, o.restingUpSide());
    }

    @Test
    public void verticalJumpIsMovingButRobotTurnMakesItUnknown() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        run(e, 0, 8, 0, 15, RED_AUD);
        assertEquals(HiveObservation.State.MOVING, e.update(frame(400, 0, 21, RED_AUD), 0, 400 * MS).state);

        HiveStateEstimator e2 = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        run(e2, 0, 8, 0, 15, RED_AUD);
        HiveObservation o = e2.update(frame(400, 0, 15, RED_AUD), 150, 400 * MS);   // turning 150 dps
        assertEquals(HiveObservation.State.UNKNOWN, o.state);
        assertTrue(o.evidence.contains("not trusted"));
    }

    @Test
    public void bothClustersVisibleIsAmbiguousAndNotATarget() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        run(e, 0, 8, 0, 15, RED_AUD);
        HiveObservation o = e.update(frame(400, 0, 15, 34, 35, 30, 31), 0, 400 * MS);
        assertEquals(HiveObservation.State.UNKNOWN, o.state);
        assertFalse(o.targetValid);
    }

    @Test
    public void duplicateFramesDoNotCountAsConsistentEvidence() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        VisionFrame f = frame(0, 0, 15, RED_AUD);
        HiveObservation o = null;
        for (int k = 0; k < 10; k++) o = e.update(f, 0, k * 20 * MS);
        assertEquals(1, o.consistentFrames);
    }

    @Test
    public void otherAllianceTagsAreIgnored() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        HiveObservation o = run(e, 0, 10, 0, 15, new int[]{38, 39});
        assertEquals(HiveObservation.State.LOST, o.state);
    }

    @Test
    public void aimErrorCompensatesRotationSinceCapture() {
        HiveStateEstimator e = new HiveStateEstimator(Alliance.RED, th(), EventLog.disabled());
        HiveObservation o = run(e, 0, 8, -5, 15, RED_AUD);             // target 5 deg left -> +5
        // robot already turned 3 deg CCW since the frame was captured
        assertEquals(2.0, o.aimErrorNowDeg(Math.toRadians(93), Math.toRadians(90)), 1e-9);
    }

    // ------------------------------------------------------------ flywheel

    @Test
    public void unmeasuredReadySpeedIsNeverReady() {
        FlywheelMonitor f = new FlywheelMonitor(Double.NaN, 40, 45, 20, 80, 500, EventLog.disabled());
        f.update(0, 1500);
        assertFalse(f.calibrated());
        assertFalse(f.ready());
    }

    @Test
    public void readyBandHasHysteresis() {
        FlywheelMonitor f = new FlywheelMonitor(1500, 40, 45, 20, 80, 500, EventLog.disabled());
        f.update(0, 1450);
        assertFalse(f.ready());
        f.update(1, 1465);
        assertTrue(f.ready());
        f.update(2, 1445);              // below 1460 but above 1440: stays ready
        assertTrue(f.ready());
        f.update(3, 1435);
        assertFalse(f.ready());
        f.update(4, 1455);              // needs 1460 to re-enter
        assertFalse(f.ready());
    }

    @Test
    public void flywheelDipCountsEachBallOnce() {
        EventLog log = new EventLog("t", 1024);
        FlywheelMonitor f = new FlywheelMonitor(1500, 40, 45, 20, 80, 500, log);
        f.update(0, 1500);
        f.setFeedOpen(true, 0);
        double[] trace = {1500, 1490, 1400, 1380, 1410, 1470, 1495, 1390, 1450, 1500};   // two dips
        for (int k = 0; k < trace.length; k++) f.update((k + 1) * 10 * MS, trace[k]);
        assertEquals(2, f.launches());
        f.setFeedOpen(false, 200 * MS);
        f.update(800 * MS, 1300);      // window over: not counted
        assertEquals(2, f.launches());
        boolean noted = false;
        for (String line : log.drainNow()) {
            Map<String, Object> m = JsonLine.parse(line);
            if ("launch_detected".equals(JsonLine.str(m, "type")))
                noted |= JsonLine.str(m, "note").contains("not proof of scoring");
        }
        assertTrue(noted);
    }

    // ------------------------------------------------------------ readiness

    private static ShotReadiness.Inputs allGood() {
        return new ShotReadiness.Inputs(true, true, 0.5, true, HiveObservation.State.READY, true, true, true);
    }

    @Test
    public void reportsEveryInhibitAtOnce() {
        ShotReadiness r = new ShotReadiness(1.5, 2.5, 200 * MS, false);
        ShotReadiness.Result res = r.evaluate(new ShotReadiness.Inputs(false, false, Double.NaN, true,
                HiveObservation.State.MOVING, false, false, false), 0);
        assertTrue(res.inhibits.contains(Inhibit.NOT_REQUESTED));
        assertTrue(res.inhibits.contains(Inhibit.NO_TARGET));
        assertTrue(res.inhibits.contains(Inhibit.HIVE_NOT_READY));
        assertTrue(res.inhibits.contains(Inhibit.NOT_ALIGNED));
        assertTrue(res.inhibits.contains(Inhibit.FLYWHEEL_UNCALIBRATED));
        assertTrue(res.inhibits.contains(Inhibit.FEEDER_NOT_READY));
        assertFalse(res.permitted);
    }

    @Test
    public void noCameraMeansNoFeedUnlessExplicitlyWaived() {
        ShotReadiness strict = new ShotReadiness(1.5, 2.5, 0, false);
        ShotReadiness.Inputs noCam = new ShotReadiness.Inputs(true, true, 0.5, false, null, true, true, true);
        assertTrue(strict.evaluate(noCam, 0).inhibits.contains(Inhibit.HIVE_UNOBSERVED));
        ShotReadiness waived = new ShotReadiness(1.5, 2.5, 0, true);
        assertTrue(waived.evaluate(noCam, 0).permitted);
    }

    @Test
    public void permissionNeedsDwell() {
        ShotReadiness r = new ShotReadiness(1.5, 2.5, 200 * MS, false);
        ShotReadiness.Result a = r.evaluate(allGood(), 0);
        assertTrue(a.conditionsMet);
        assertFalse(a.permitted);
        assertTrue(a.inhibits.contains(Inhibit.NOT_STABLE));
        assertTrue(r.evaluate(allGood(), 200 * MS).permitted);
    }

    // ------------------------------------------------------------ assist state machine

    private static ShootingAssist assist(EventLog log) {
        ShootingAssist.Tuning tu = new ShootingAssist.Tuning(0.015, 0.05, 0.5, 1.5, 0.25,
                2000, 2500, 2500, 1500, 150);
        return new ShootingAssist(tu, new ShotReadiness(1.5, 2.5, 200 * MS, false), log, "teleop", 0);
    }

    private static ShootingAssist.Inputs in(boolean req, double stick, boolean target, double err,
                                            HiveObservation.State hive, boolean flyReady) {
        return new ShootingAssist.Inputs(req, stick, target, err, true, hive, true, flyReady);
    }

    @Test
    public void fullSequenceReachesFeedOnlyWhenEverythingHolds() {
        ShootingAssist a = assist(EventLog.disabled());
        HiveObservation.State R = HiveObservation.State.READY;
        assertEquals(State.MANUAL, a.update(in(false, 0, true, 5, R, true), 0).state);
        ShootingAssist.Output o = a.update(in(true, 0, false, Double.NaN, R, true), 10 * MS);
        assertEquals(State.ACQUIRE, o.state);
        assertEquals(0.0, o.turnPower, 0);                     // owns rotation, holds it still
        o = a.update(in(true, 0, true, 10, R, true), 20 * MS);
        assertEquals(State.ALIGN, o.state);
        assertTrue(o.turnPower > 0);                            // target left -> CCW
        assertFalse(o.stopperOpen);
        o = a.update(in(true, 0, true, 1.0, R, true), 30 * MS);
        assertEquals(State.READY, o.state);
        assertFalse(o.stopperOpen);
        o = a.update(in(true, 0, true, 1.0, R, true), 240 * MS);
        assertEquals(State.FEED, o.state);
        assertTrue(o.stopperOpen && o.feedIntake);
    }

    private static ShootingAssist feeding(EventLog log) {
        ShootingAssist a = assist(log);
        HiveObservation.State R = HiveObservation.State.READY;
        a.update(in(true, 0, true, 1, R, true), 0);
        a.update(in(true, 0, true, 1, R, true), 10 * MS);
        a.update(in(true, 0, true, 1, R, true), 20 * MS);
        a.update(in(true, 0, true, 1, R, true), 230 * MS);
        assertEquals(State.FEED, a.state());
        return a;
    }

    @Test
    public void tipDuringFeedClosesStopperSameLoopAndLogsCommittedBall() {
        EventLog log = new EventLog("t", 4096);
        ShootingAssist a = feeding(log);
        ShootingAssist.Output o = a.update(in(true, 0, true, 1, HiveObservation.State.MOVING, true), 500 * MS);
        assertEquals(State.RECOVER, o.state);
        assertFalse(o.stopperOpen);
        assertFalse(o.feedIntake);
        boolean committed = false;
        for (String line : log.drainNow()) {
            Map<String, Object> m = JsonLine.parse(line);
            if ("feed_abort".equals(JsonLine.str(m, "type"))) committed = JsonLine.bool(m, "committed_launch_possible");
        }
        assertTrue("stopper was open 270 ms > 150 ms travel", committed);
    }

    @Test
    public void recoversAfterTipAndLogsTipToReadyTime() {
        EventLog log = new EventLog("t", 4096);
        ShootingAssist a = feeding(log);
        a.update(in(true, 0, true, 1, HiveObservation.State.MOVING, true), 500 * MS);
        a.update(in(true, 0, true, 1, HiveObservation.State.UNKNOWN, true), 600 * MS);
        ShootingAssist.Output o = a.update(in(true, 0, true, 1, HiveObservation.State.READY, true), 1200 * MS);
        assertEquals(State.READY, o.state);
        double recovery = Double.NaN;
        for (String line : log.drainNow()) {
            Map<String, Object> m = JsonLine.parse(line);
            if ("recovery_time".equals(JsonLine.str(m, "type"))) recovery = JsonLine.num(m, "tip_to_ready_ms");
        }
        assertEquals(700.0, recovery, 1e-6);
    }

    @Test
    public void releaseAndOverrideTakeEffectInTheSameLoop() {
        ShootingAssist a = feeding(EventLog.disabled());
        ShootingAssist.Output o = a.update(in(false, 0, true, 1, HiveObservation.State.READY, true), 300 * MS);
        assertEquals(State.MANUAL, o.state);
        assertFalse(o.stopperOpen);
        assertTrue(Double.isNaN(o.turnPower));

        ShootingAssist b = feeding(EventLog.disabled());
        o = b.update(in(true, 0.6, true, 1, HiveObservation.State.READY, true), 300 * MS);
        assertEquals(State.MANUAL, o.state);
        // still holding the button: stays MANUAL until released and pressed again
        assertEquals(State.MANUAL, b.update(in(true, 0, true, 1, HiveObservation.State.READY, true), 310 * MS).state);
        b.update(in(false, 0, true, 1, HiveObservation.State.READY, true), 320 * MS);
        // re-press engages again (ACQUIRE, and straight on to ALIGN since a target is visible)
        assertEquals(State.ALIGN, b.update(in(true, 0, true, 1, HiveObservation.State.READY, true), 330 * MS).state);
    }

    @Test
    public void noTargetFaultsAfterTimeoutAndReleasesRotation() {
        ShootingAssist a = assist(EventLog.disabled());
        a.update(in(true, 0, false, Double.NaN, HiveObservation.State.LOST, true), 0);
        ShootingAssist.Output o = a.update(in(true, 0, false, Double.NaN, HiveObservation.State.LOST, true), 2100 * MS);
        assertEquals(State.FAULT, o.state);
        assertFalse("FAULT hands control back to the driver", o.engaged);
        assertTrue(Double.isNaN(o.turnPower));
        assertFalse(o.stopperOpen);
        assertTrue(a.faultReason().contains("no target"));
    }

    @Test
    public void feedWindowIsBounded() {
        ShootingAssist a = feeding(EventLog.disabled());
        ShootingAssist.Output o = a.update(in(true, 0, true, 1, HiveObservation.State.READY, true), 1800 * MS);
        assertFalse(o.stopperOpen);
        assertEquals(State.READY, o.state);
    }

    @Test
    public void flywheelDropDuringAlignBlocksFeed() {
        ShootingAssist a = assist(EventLog.disabled());
        HiveObservation.State R = HiveObservation.State.READY;
        a.update(in(true, 0, true, 1, R, false), 0);
        a.update(in(true, 0, true, 1, R, false), 10 * MS);
        ShootingAssist.Output o = a.update(in(true, 0, true, 1, R, false), 500 * MS);
        assertEquals(State.ALIGN, o.state);
        assertTrue(o.inhibits.contains(Inhibit.FLYWHEEL_NOT_READY));
    }
}
