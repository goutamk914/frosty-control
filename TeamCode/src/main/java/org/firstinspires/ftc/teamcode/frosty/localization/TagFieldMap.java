package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.Rigid3;

import java.util.Collections;
import java.util.HashMap;
import java.util.Map;

/**
 * Field pose of each BIOBUZZ AprilTag, PER HIVE RESTING STATE.
 * <p>
 * BIOBUZZ has no fixed AprilTags: all 16 are on the HIVE CELLS, which tip. A tag is only a
 * usable landmark while its HIVE is at rest in a known stable state, and its field pose is
 * different in each state. So the key is (tag id, which CELL of that HIVE is facing up).
 * <p>
 * Poses are 3D, inches/radians, FIELD frame (Pedro corner origin, z up from the tiles), in
 * the frosty tag convention: origin at the tag center, +Z out of the printed face toward a
 * viewer, +X to the viewer's right, +Y up in the viewer's image.
 * <p>
 * STATUS: UNMEASURED. The manual gives frame dimensions but not the resting tilt angle of
 * each CELL or the cluster positions in field coordinates. {@link #unmeasured()} is empty,
 * so the solver produces no measurements and Project 3 stays in log-only/odometry mode.
 * Fill this in from physical measurement (docs/frosty/PROJECT3.md, "Tag field map").
 * Do NOT fill it from guesses.
 */
public final class TagFieldMap {

    private final Map<Integer, Rigid3> poses;
    private final String source;

    private TagFieldMap(Map<Integer, Rigid3> poses, String source) {
        this.poses = Collections.unmodifiableMap(poses);
        this.source = source;
    }

    /** The current state of knowledge: no measured tag poses. */
    public static TagFieldMap unmeasured() {
        return new TagFieldMap(new HashMap<Integer, Rigid3>(), "UNMEASURED");
    }

    public static Builder builder(String source) {
        return new Builder(source);
    }

    /** Field pose of {@code tagId} when its HIVE rests with {@code upSide} facing up, or null if unknown. */
    public Rigid3 tagInField(int tagId, CellSide upSide) {
        if (upSide == null) return null;
        return poses.get(key(tagId, upSide));
    }

    public boolean isEmpty() { return poses.isEmpty(); }

    public int size() { return poses.size(); }

    /** Where the values came from (measurement record), or "UNMEASURED". */
    public String source() { return source; }

    private static int key(int tagId, CellSide upSide) {
        return tagId * 2 + (upSide == CellSide.AUDIENCE ? 0 : 1);
    }

    public static final class Builder {
        private final Map<Integer, Rigid3> poses = new HashMap<>();
        private final String source;

        private Builder(String source) {
            this.source = source;
        }

        public Builder put(int tagId, CellSide upSide, Rigid3 tagInField) {
            if (!HiveTagLayout.isHiveTag(tagId)) throw new IllegalArgumentException("not a HIVE tag: " + tagId);
            if (tagInField == null || !tagInField.isFinite()) throw new IllegalArgumentException("bad pose for " + tagId);
            poses.put(key(tagId, upSide), tagInField);
            return this;
        }

        public TagFieldMap build() {
            return new TagFieldMap(new HashMap<>(poses), source);
        }
    }
}
