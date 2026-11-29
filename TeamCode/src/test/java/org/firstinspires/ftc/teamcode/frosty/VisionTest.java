package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.Rigid3;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;
import org.junit.Test;

/** 3D transforms, capture-time estimation, dedupe, pipeline switching, tag layout. SYNTHETIC data. */
public class VisionTest {

    // ---------------- Rigid3

    @Test
    public void composeWithInverseIsIdentity() {
        Rigid3 a = Rigid3.fromYpr(0.7, -0.2, 0.3, 5, -2, 11);
        Rigid3 id = a.compose(a.inverse());
        double[] p = id.apply(1, 2, 3);
        assertArrayEquals(new double[]{1, 2, 3}, p, 1e-9);
    }

    @Test
    public void yawOnlyRotationMatchesPlanarMath() {
        Rigid3 r = Rigid3.fromYpr(Math.toRadians(90), 0, 0, 10, 0, 0);
        double[] p = r.apply(1, 0, 0);              // +X rotated to +Y, then shifted
        assertArrayEquals(new double[]{10, 1, 0}, p, 1e-9);
        assertEquals(Math.toRadians(90), r.yaw(), 1e-9);
    }

    @Test
    public void composeAppliesRightOperandFirst() {
        Rigid3 shift = Rigid3.fromYpr(0, 0, 0, 1, 0, 0);
        Rigid3 turn = Rigid3.fromYpr(Math.toRadians(90), 0, 0, 0, 0, 0);
        assertArrayEquals(new double[]{0, 1, 0}, turn.compose(shift).apply(0, 0, 0), 1e-9);
        assertArrayEquals(new double[]{1, 0, 0}, shift.compose(turn).apply(0, 0, 0), 1e-9);
    }

    // ---------------- VisionFrame timing

    @Test
    public void captureTimeSubtractsStalenessAndLatenciesOnce() {
        long read = FakeClock.ms(10_000);
        VisionFrame f = new VisionFrame(0, 1, 42.0, read, 8, 20, 12, 3, null, null);
        assertEquals(read - FakeClock.ms(8), f.receiptNanos);
        assertEquals(read - FakeClock.ms(8 + 20 + 12 + 3), f.captureNanos);
        assertEquals(43.0, f.ageMs(read), 1e-6);
    }

    @Test
    public void sameCameraStampIsADuplicate() {
        VisionFrame a = new VisionFrame(0, 1, 42.0, FakeClock.ms(100), 0, 0, 0, 0, null, null);
        VisionFrame b = new VisionFrame(0, 1, 42.0, FakeClock.ms(105), 5, 0, 0, 0, null, null);
        VisionFrame c = new VisionFrame(0, 1, 42.1, FakeClock.ms(110), 0, 0, 0, 0, null, null);
        assertTrue(b.sameResultAs(a));
        assertFalse(c.sameResultAs(a));
        assertFalse(VisionFrame.none("x", 0, 0).sameResultAs(VisionFrame.none("x", 0, 0)));
    }

    // ---------------- PipelineScheduler

    @Test
    public void onlyOwnerMaySwitch() {
        PipelineScheduler s = new PipelineScheduler(0, 0, FakeClock.ms(100));
        assertFalse(s.request("collection", 1, FakeClock.ms(10)));
        assertTrue(s.claim("collection"));
        assertFalse(s.claim("shooting"));
        assertTrue(s.request("collection", 1, FakeClock.ms(10)));
        assertTrue(s.needsCommand());
        assertFalse(s.needsCommand());
        assertEquals(1, s.generation());
        s.commandFailed();                       // camera refused: must be re-sent
        assertTrue(s.needsCommand());
    }

    @Test
    public void framesAroundASwitchAreRejectedWithReasons() {
        PipelineScheduler s = new PipelineScheduler(0, 0, FakeClock.ms(100));
        s.claim("c");
        long sw = FakeClock.ms(1000);
        s.request("c", 1, sw);
        // old pipeline frame arriving after the switch
        VisionFrame oldPipe = new VisionFrame(0, 0, 1, sw + FakeClock.ms(50), 0, 10, 5, 0, null, null);
        assertEquals("wrong_pipeline", s.rejectReason(oldPipe));
        // new pipeline but image captured before the switch command
        VisionFrame early = new VisionFrame(1, 1, 2, sw + FakeClock.ms(20), 0, 30, 5, 0, null, null);
        assertEquals("captured_before_switch", s.rejectReason(early));
        // new pipeline, captured after switch, but inside settle time
        VisionFrame settling = new VisionFrame(1, 1, 3, sw + FakeClock.ms(80), 0, 10, 5, 0, null, null);
        assertEquals("pipeline_settling", s.rejectReason(settling));
        VisionFrame good = new VisionFrame(1, 1, 4, sw + FakeClock.ms(150), 0, 10, 5, 0, null, null);
        assertNull(s.rejectReason(good));
        assertEquals("no_result", s.rejectReason(VisionFrame.none("no_result", 0, 1)));
    }

    // ---------------- HIVE tag layout (manual 9.9)

    @Test
    public void tagIdsMapToCells() {
        assertEquals(Alliance.RED, HiveTagLayout.allianceOf(30));
        assertEquals(CellSide.FAR, HiveTagLayout.sideOf(33));
        assertEquals(CellSide.AUDIENCE, HiveTagLayout.sideOf(34));
        assertEquals(Alliance.RED, HiveTagLayout.allianceOf(37));
        assertEquals(Alliance.BLUE, HiveTagLayout.allianceOf(38));
        assertEquals(CellSide.AUDIENCE, HiveTagLayout.sideOf(41));
        assertEquals(CellSide.FAR, HiveTagLayout.sideOf(45));
        assertNull(HiveTagLayout.allianceOf(20));
        assertArrayEquals(new int[]{42, 43, 44, 45}, HiveTagLayout.clusterIds(Alliance.BLUE, CellSide.FAR));
        assertArrayEquals(new int[]{34, 35, 36, 37}, HiveTagLayout.clusterIds(Alliance.RED, CellSide.AUDIENCE));
    }
}
