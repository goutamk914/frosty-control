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
 * Turns the AprilTags in one frame into a robot FIELD pose — but only from tags whose HIVE is
 * known to be at rest, using that resting state's tag poses.
 * <pre>
 *   robotInField = tagInField(id, upSide) * cameraInTag * inverse(cameraInRobot)
 * </pre>
 * Each usable tag gives its own robot pose; the result is their mean (circular mean for
 * heading), and the spread between them is reported as a quality indicator. Tags are skipped
 * (and counted by reason) when: not a HIVE tag, its HIVE is not stable, no map entry, or the
 * camera gave no 3D pose.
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
    private final Rigid3 robotInCamera;

    /** @param cameraInRobot camera mount: inches, z = lens height above tiles, Rz(yaw)Ry(pitch). */
    public TagPoseSolver(TagFieldMap map, Rigid3 cameraInRobot) {
        this.map = map;
        this.robotInCamera = cameraInRobot.inverse();
    }

    public Result solve(VisionFrame frame, HiveRestState hive) {
        if (frame == null || !frame.valid) return new Result(null, "no_frame", 0, 0, 0, 0);
        int notHive = 0, moving = 0, notInMap = 0, no3d = 0;
        List<Rigid3> sols = new ArrayList<>();
        List<Integer> ids = new ArrayList<>();
        double distSum = 0;
        for (TagSighting t : frame.tags) {
            Alliance a = HiveTagLayout.allianceOf(t.id);
            if (a == null) { notHive++; continue; }
            CellSide up = hive.upSide(a);
            if (up == null) { moving++; continue; }
            Rigid3 tagInField = map.tagInField(t.id, up);
            if (tagInField == null) { notInMap++; continue; }
            if (t.cameraInTag == null || !t.cameraInTag.isFinite()) { no3d++; continue; }
            sols.add(tagInField.compose(t.cameraInTag).compose(robotInCamera));
            ids.add(t.id);
            distSum += Math.sqrt(t.cameraInTag.x * t.cameraInTag.x + t.cameraInTag.y * t.cameraInTag.y
                    + t.cameraInTag.z * t.cameraInTag.z);
        }
        if (sols.isEmpty()) {
            String reason = frame.tags.isEmpty() ? "no_tags"
                    : moving > 0 ? "hive_not_stable"
                    : notInMap > 0 ? "tag_not_in_map"
                    : no3d > 0 ? "no_3d_pose" : "no_hive_tags";
            return new Result(null, reason, notHive, moving, notInMap, no3d);
        }
        double sx = 0, sy = 0, sz = 0, sc = 0, ss = 0;
        for (Rigid3 s : sols) {
            sx += s.x;
            sy += s.y;
            sz += s.z;
            sc += Math.cos(s.yaw());
            ss += Math.sin(s.yaw());
        }
        int n = sols.size();
        Pose2d mean = new Pose2d(sx / n, sy / n, Math.atan2(ss, sc));
        double spread = 0;
        for (Rigid3 s : sols) spread = Math.max(spread, Math.hypot(s.x - mean.x, s.y - mean.y));
        int[] idArr = new int[n];
        for (int i = 0; i < n; i++) idArr[i] = ids.get(i);
        VisionPoseMeasurement m = new VisionPoseMeasurement(frame.captureNanos, frame.receiptNanos,
                frame.sourceStamp, mean, idArr, distSum / n, spread, sz / n, true);
        return new Result(m, null, notHive, moving, notInMap, no3d);
    }
}
