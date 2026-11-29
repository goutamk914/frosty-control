package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.Rigid3;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame.TagSighting;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns the AprilTags in one frame into a robot FIELD POSITION — only from tags whose HIVE is
 * known to be at rest, using that resting state's tag poses.
 * <pre>
 *   lensInField  = tagInField(id, upSide) applied to lensPosInTag        (position only)
 *   robotXY      = lensInField.xy - R(headingAtCapture) * (camFwd, camLeft)
 *   heightError  = lensInField.z - camHeight                              (should be ~0)
 * </pre>
 * OBSERVABILITY: only POSITION is measured. Heading is taken from odometry at capture time
 * and {@code headingObservable} is false, so no heading correction can be applied. Using the
 * camera's reported rotation would need its axis convention verified on Frosty first; until
 * then we use the one quantity whose convention is a simple sign check (lens position).
 * <p>
 * Each usable tag gives its own robot position; the result is their mean, and the largest
 * distance from the mean ("spread") is reported as a quality indicator.
 */
public final class TagPoseSolver {

    /** Which CELL of a HIVE is up, or null when that HIVE is not known to be at rest. */
    public interface HiveRestState {
        CellSide upSide(Alliance hive);
    }

    /** Solver output: a measurement, or null with the reason. */
    public static final class Result {
        public final VisionPoseMeasurement measurement;
        public final String reason;
        public final int skippedNotHive, skippedHiveMoving, skippedNotInMap, skippedNo3d;

        Result(VisionPoseMeasurement m, String reason, int notHive, int moving, int notInMap, int no3d) {
            this.measurement = m;
            this.reason = reason;
            this.skippedNotHive = notHive;
            this.skippedHiveMoving = moving;
            this.skippedNotInMap = notInMap;
            this.skippedNo3d = no3d;
        }
    }

    private final TagFieldMap map;
    private final double camFwd, camLeft, camHeight;

    /** Camera lens position on the robot, inches (forward, left, height above tiles). */
    public TagPoseSolver(TagFieldMap map, double camFwdIn, double camLeftIn, double camHeightIn) {
        this.map = map;
        this.camFwd = camFwdIn;
        this.camLeft = camLeftIn;
        this.camHeight = camHeightIn;
    }

    /**
     * @param headingAtCapture odometry heading (radians) at frame.captureNanos; NaN = not available
     */
    public Result solve(VisionFrame frame, HiveRestState hive, double headingAtCapture) {
        if (frame == null || !frame.valid) return new Result(null, "no_frame", 0, 0, 0, 0);
        if (Double.isNaN(headingAtCapture)) return new Result(null, "no_heading_at_capture", 0, 0, 0, 0);
        int notHive = 0, moving = 0, notInMap = 0, no3d = 0;
        List<double[]> sols = new ArrayList<>();
        List<Integer> ids = new ArrayList<>();
        double distSum = 0;
        double c = Math.cos(headingAtCapture), s = Math.sin(headingAtCapture);
        for (TagSighting t : frame.tags) {
            Alliance a = HiveTagLayout.allianceOf(t.id);
            if (a == null) { notHive++; continue; }
            CellSide up = hive.upSide(a);
            if (up == null) { moving++; continue; }
            Rigid3 tagInField = map.tagInField(t.id, up);
            if (tagInField == null) { notInMap++; continue; }
            double[] p = t.cameraPosInTag;
            if (p == null || p.length != 3 || Double.isNaN(p[0] + p[1] + p[2])) { no3d++; continue; }
            double[] lens = tagInField.apply(p[0], p[1], p[2]);
            sols.add(new double[]{lens[0] - (camFwd * c - camLeft * s), lens[1] - (camFwd * s + camLeft * c),
                    lens[2] - camHeight});
            ids.add(t.id);
            distSum += Math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        }
        if (sols.isEmpty()) {
            String reason = frame.tags.isEmpty() ? "no_tags"
                    : moving > 0 ? "hive_not_stable"
                    : notInMap > 0 ? "tag_not_in_map"
                    : no3d > 0 ? "no_3d_pose" : "no_hive_tags";
            return new Result(null, reason, notHive, moving, notInMap, no3d);
        }
        double sx = 0, sy = 0, sz = 0;
        for (double[] v : sols) { sx += v[0]; sy += v[1]; sz += v[2]; }
        int n = sols.size();
        double mx = sx / n, my = sy / n;
        double spread = 0;
        for (double[] v : sols) spread = Math.max(spread, Math.hypot(v[0] - mx, v[1] - my));
        int[] idArr = new int[n];
        for (int i = 0; i < n; i++) idArr[i] = ids.get(i);
        VisionPoseMeasurement m = new VisionPoseMeasurement(frame.captureNanos, frame.receiptNanos,
                frame.sourceStamp, new Pose2d(mx, my, headingAtCapture), idArr, distSum / n, spread, sz / n, false);
        return new Result(m, null, notHive, moving, notInMap, no3d);
    }
}
