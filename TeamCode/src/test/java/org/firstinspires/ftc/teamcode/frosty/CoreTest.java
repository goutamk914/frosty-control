package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter.Actuator;
import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.core.Frames;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.HysteresisBand;
import org.firstinspires.ftc.teamcode.frosty.core.Param;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.core.PoseHistory;
import org.firstinspires.ftc.teamcode.frosty.core.StableTimer;
import org.junit.Test;

/** Frames, angle wraparound, pose history, dwell/hysteresis, actuator ownership. All inputs SYNTHETIC. */
public class CoreTest {

    private static final double EPS = 1e-9;

    // ---------------- angles

    @Test
    public void wrapHandlesSeamAndManyTurns() {
        assertEquals(Math.PI, Angles.wrap(Math.PI), EPS);
        assertEquals(Math.PI, Angles.wrap(-Math.PI), EPS);          // (-PI, PI]
        assertEquals(0.1, Angles.wrap(0.1 + 6 * Math.PI), 1e-9);
        assertEquals(-0.1, Angles.wrap(-0.1 - 10 * Math.PI), 1e-9);
    }

    @Test
    public void diffTakesShortWayAcrossSeam() {
        double from = Math.toRadians(179), to = Math.toRadians(-179);
        assertEquals(Math.toRadians(2), Angles.diff(to, from), 1e-9);
        assertEquals(Math.toRadians(-2), Angles.diff(from, to), 1e-9);
    }

    @Test
    public void lerpAcrossSeamStaysNearPi() {
        double mid = Angles.lerp(Math.toRadians(170), Math.toRadians(-170), 0.5);
        assertEquals(Math.PI, Math.abs(mid), 1e-9);
    }

    // ---------------- poses and frames

    @Test
    public void transformThenRelativeRoundTrips() {
        Pose2d robot = new Pose2d(40, 60, Math.toRadians(90));
        Pose2d camOnRobot = new Pose2d(6, -2, Math.toRadians(10));
        Pose2d camField = robot.transform(camOnRobot);
        // Facing +Y: forward 6 -> +6 y; right 2 (left -2) -> +2 x
        assertEquals(42, camField.x, 1e-9);
        assertEquals(66, camField.y, 1e-9);
        assertEquals(Math.toRadians(100), camField.heading, 1e-9);
        Pose2d back = robot.relative(camField);
        assertEquals(camOnRobot.x, back.x, 1e-9);
        assertEquals(camOnRobot.y, back.y, 1e-9);
        assertEquals(camOnRobot.heading, back.heading, 1e-9);
    }

    @Test
    public void inverseComposesToIdentity() {
        Pose2d p = new Pose2d(10, -4, 2.5);
        Pose2d id = p.transform(p.inverse());
        assertEquals(0, id.x, 1e-9);
        assertEquals(0, id.y, 1e-9);
        assertEquals(0, id.heading, 1e-9);
    }

    @Test
    public void ftcToFieldMatchesExistingLimelightConvention() {
        // Field center in FTC meters is (0,0) -> Pedro (72,72); FTC yaw 90deg -> heading 0.
        Pose2d p = Frames.ftcToField(0, 0, Math.toRadians(90));
        assertEquals(72, p.x, 1e-9);
        assertEquals(72, p.y, 1e-9);
        assertEquals(0, p.heading, 1e-9);
        Pose2d q = Frames.ftcToField(1.0, 0, 0);   // +1 m FTC x -> 39.37 in toward lower Pedro y
        assertEquals(72 - 39.3701, q.y, 1e-6);
    }

    @Test
    public void bearingFromTxIsCcwPositive() {
        assertTrue(Frames.bearingFromTx(5) < 0);   // target right -> turn clockwise (negative)
        assertTrue(Frames.bearingFromTx(-5) > 0);
    }

    // ---------------- pose history

    @Test
    public void historyInterpolatesBetweenSamples() {
        PoseHistory h = new PoseHistory(10, FakeClock.ms(10));
        h.add(FakeClock.ms(0), new Pose2d(0, 0, 0));
        h.add(FakeClock.ms(10), new Pose2d(10, 0, Math.toRadians(20)));
        Pose2d mid = h.at(FakeClock.ms(5));
        assertEquals(5, mid.x, 1e-9);
        assertEquals(Math.toRadians(10), mid.heading, 1e-9);
    }

    @Test
    public void historyRefusesTimesItDoesNotCover() {
        PoseHistory h = new PoseHistory(3, FakeClock.ms(5));
        for (int i = 0; i < 5; i++) h.add(FakeClock.ms(i * 10), new Pose2d(i, 0, 0));
        // capacity 3 -> oldest kept is t=20ms
        assertNull(h.at(FakeClock.ms(15)));
        assertNotNull(h.at(FakeClock.ms(25)));
        assertNotNull(h.at(FakeClock.ms(44)));        // within forward tolerance of newest (40)
        assertNull(h.at(FakeClock.ms(46)));
    }

    @Test
    public void historyIgnoresOutOfOrderAndNonFinite() {
        PoseHistory h = new PoseHistory(4, 0);
        assertTrue(h.add(100, new Pose2d(0, 0, 0)));
        assertFalse(h.add(100, new Pose2d(1, 0, 0)));
        assertFalse(h.add(50, new Pose2d(1, 0, 0)));
        assertFalse(h.add(200, new Pose2d(Double.NaN, 0, 0)));
        assertEquals(1, h.size());
    }

    @Test
    public void historyInterpolatesHeadingAcrossSeam() {
        PoseHistory h = new PoseHistory(4, 0);
        h.add(0, new Pose2d(0, 0, Math.toRadians(178)));
        h.add(10, new Pose2d(0, 0, Math.toRadians(-178)));
        assertEquals(Math.PI, Math.abs(h.at(5).heading), 1e-9);
    }

    @Test
    public void shiftAllMovesPastPosesIntoCorrectedFrame() {
        PoseHistory h = new PoseHistory(4, 0);
        h.add(0, new Pose2d(10, 10, 0));
        h.add(10, new Pose2d(20, 10, 0));
        h.shiftAll(1.5, -2, 0);
        assertEquals(11.5, h.at(0).x, 1e-9);
        assertEquals(8, h.at(10).y, 1e-9);
    }

    // ---------------- dwell and hysteresis

    @Test
    public void stableTimerRequiresContinuousTruth() {
        StableTimer t = new StableTimer(FakeClock.ms(200));
        assertFalse(t.update(true, FakeClock.ms(0)));
        assertFalse(t.update(true, FakeClock.ms(150)));
        assertFalse(t.update(false, FakeClock.ms(160)));       // restart
        assertFalse(t.update(true, FakeClock.ms(170)));
        assertFalse(t.update(true, FakeClock.ms(360)));
        assertTrue(t.update(true, FakeClock.ms(370)));
    }

    @Test
    public void hysteresisDoesNotChatterAtThreshold() {
        HysteresisBand b = new HysteresisBand(1.5, 2.5);
        assertTrue(b.update(1.4));
        assertTrue(b.update(2.0));
        assertTrue(b.update(-2.5));
        assertFalse(b.update(2.6));
        assertFalse(b.update(2.0));
        assertTrue(b.update(-1.5));
        assertFalse(b.update(Double.NaN));
    }

    // ---------------- actuator ownership

    @Test
    public void onlyOneOwnerPerActuator() {
        final StringBuilder events = new StringBuilder();
        ActuatorArbiter arb = new ActuatorArbiter(new ActuatorArbiter.Listener() {
            @Override
            public void onChange(Actuator a, String from, String to) {
                events.append(a).append(':').append(from).append("->").append(to).append(';');
            }
        });
        assertTrue(arb.claim(Actuator.DRIVE_ROTATION, ActuatorArbiter.DRIVER));
        assertFalse(arb.claim(Actuator.DRIVE_ROTATION, "assist"));
        arb.release(Actuator.DRIVE_ROTATION, "assist");             // not owner: no-op
        assertTrue(arb.isOwner(Actuator.DRIVE_ROTATION, ActuatorArbiter.DRIVER));
        arb.release(Actuator.DRIVE_ROTATION, ActuatorArbiter.DRIVER);
        assertTrue(arb.claim(Actuator.DRIVE_ROTATION, "assist"));
        assertEquals("DRIVE_ROTATION:null->driver;DRIVE_ROTATION:driver->null;DRIVE_ROTATION:null->assist;",
                events.toString());
    }

    @Test
    public void claimAllIsAllOrNothing() {
        ActuatorArbiter arb = new ActuatorArbiter(null);
        arb.claim(Actuator.STOPPER, ActuatorArbiter.DRIVER);
        assertFalse(arb.claimAll("assist", Actuator.DRIVE_ROTATION, Actuator.STOPPER));
        assertNull(arb.ownerOf(Actuator.DRIVE_ROTATION));
    }

    // ---------------- config

    @Test
    public void nanParamIsNeverCalibrated() {
        Param p = Param.measured("x", Double.NaN, "u", "test", "test");
        assertFalse(p.isCalibrated());
        assertFalse(FrostyConfig.allCalibrated(FrostyConfig.Flywheel.READY_SPEED));
    }

    @Test
    public void featuresDefaultOffAndFingerprintStable() {
        assertFalse(FrostyConfig.Features.SHOOT_ASSIST);
        assertFalse(FrostyConfig.Features.POSE_CORRECTION);
        assertFalse(FrostyConfig.Features.ADAPTIVE_COLLECTION);
        assertFalse(FrostyConfig.Features.HIVE_VISION);
        assertTrue(FrostyConfig.all().size() > 50);
        assertEquals(FrostyConfig.fingerprint(), FrostyConfig.fingerprint());
    }
}
