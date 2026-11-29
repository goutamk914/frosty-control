package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.TagFieldMap;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.junit.Test;

import java.util.List;

/** The current configuration must keep every feature OFF, with written reasons. */
public class FactoryTest {

    private static boolean contains(List<String> list, String fragment) {
        for (String s : list) if (s.contains(fragment)) return true;
        return false;
    }

    @Test
    public void everyFeatureIsBlockedTodayWithReasons() {
        List<String> shoot = FrostyFactory.shootAssistBlockers(false);
        assertTrue(contains(shoot, "SHOOT_ASSIST is false"));
        assertTrue(contains(shoot, "flywheel.readySpeed"));
        assertTrue(contains(shoot, "no camera"));

        List<String> loc = FrostyFactory.correctionBlockers(false, TagFieldMap.unmeasured());
        assertTrue(contains(loc, "TagFieldMap is unmeasured"));
        assertTrue(contains(loc, "convention not verified"));

        List<String> col = FrostyFactory.collectionBlockers(false);
        assertTrue(contains(col, "pedro/Constants.java"));
        assertTrue(contains(col, "no ball detections"));
        assertTrue("geometry the controller drives with must be measured", contains(col, "robot.intakeForward"));
        assertTrue(contains(col, "camera.transportLatency"));
        assertTrue(contains(loc, "hive.stableFrames"));
        assertTrue(contains(FrostyFactory.baselineBlockers(), "placeholder"));
    }

    @Test
    public void correctModeIsDowngradedByTheFactory() {
        LocalizationManager m = FrostyFactory.localization(LocalizationManager.Mode.CORRECT,
                FrostyFactory.correctionBlockers(false, TagFieldMap.unmeasured()), FrostyFactory.poseHistory(),
                new LocalizationManager.PoseIO() {
                    @Override
                    public void setPose(Pose2d pose) { throw new AssertionError("must not write"); }
                }, EventLog.disabled());
        assertEquals(LocalizationManager.Mode.LOG_ONLY, m.mode());
    }

    @Test
    public void componentsBuildFromConfig() {
        EventLog log = EventLog.disabled();
        assertNotNull(FrostyFactory.hiveEstimator(Alliance.BLUE, log));
        assertNotNull(FrostyFactory.flywheelMonitor(log));
        assertNotNull(FrostyFactory.shootingAssist(log, "test", 0));
        assertNotNull(FrostyFactory.tagSolver(TagFieldMap.unmeasured()));
        assertNotNull(FrostyFactory.ballProjector());
        assertNotNull(FrostyFactory.ballTracker(log));
        assertNotNull(FrostyFactory.targetSelector(FrostyFactory.collectionGeometry(true)));
        assertFalse(FrostyFactory.flywheelMonitor(log).calibrated());
    }

    @Test
    public void onlyPollenIsProjectedByDefault() {
        assertEquals(1.4, FrostyConfig.Collect.radiusFor("pollen"), 1e-9);
        assertTrue(Double.isNaN(FrostyConfig.Collect.radiusFor("nectar_blue")));
        assertTrue(Double.isNaN(FrostyConfig.Collect.radiusFor(null)));
    }

    @Test
    public void redCorridorMirrorsBlue() {
        double[] red = FrostyConfig.Collect.corridor(true);
        double[] blue = FrostyConfig.Collect.corridor(false);
        assertEquals(144 - blue[1], red[0], 1e-9);
        assertEquals(144 - blue[0], red[1], 1e-9);
    }
}
