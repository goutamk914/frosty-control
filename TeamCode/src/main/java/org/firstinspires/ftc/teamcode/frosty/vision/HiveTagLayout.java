package org.firstinspires.ftc.teamcode.frosty.vision;

/**
 * BIOBUZZ AprilTag IDs, from the competition manual section 9.9 (version believed to be
 * TU11; re-check against the current manual and Team Updates).
 * <p>
 * Four tags (one "AprilTag Cluster" sticker, 36h11, 3.25 in) sit on the BOTTOM face of each
 * CELL, facing down toward the tiles. Each HIVE (one red, one blue) has two CELLS, one on the
 * audience side and one on the far side:
 * <pre>
 *   30-33  red  CELL, far side (opposite audience)
 *   34-37  red  CELL, audience side
 *   38-41  blue CELL, audience side
 *   42-45  blue CELL, far side
 * </pre>
 * IMPORTANT: these tags MOVE when the HIVE tips. They are not fixed field landmarks.
 * <p>
 * HYPOTHESIS (unvalidated, needs real images from Frosty's camera): because the tags face
 * down from the CELL bottom, the cluster under the UPWARD-facing CELL is the one a robot
 * below can see, and the downward CELL's cluster is turned away. If true, "which cluster is
 * visible" tells us which CELL is up. {@code HiveStateEstimator} uses this only as one piece
 * of evidence and must be validated with docs/frosty/PROJECT1 capture procedure.
 */
public final class HiveTagLayout {

    public enum Alliance { RED, BLUE }

    public enum CellSide { AUDIENCE, FAR }

    public static final int FIRST_ID = 30;
    public static final int LAST_ID = 45;

    private HiveTagLayout() {}

    public static boolean isHiveTag(int id) {
        return id >= FIRST_ID && id <= LAST_ID;
    }

    /** Alliance of the CELL carrying this tag, or null for a non-HIVE tag. */
    public static Alliance allianceOf(int id) {
        if (!isHiveTag(id)) return null;
        return id <= 37 ? Alliance.RED : Alliance.BLUE;
    }

    /** Side of the CELL carrying this tag, or null for a non-HIVE tag. */
    public static CellSide sideOf(int id) {
        if (!isHiveTag(id)) return null;
        if (id <= 33) return CellSide.FAR;        // 30-33
        if (id <= 41) return CellSide.AUDIENCE;   // 34-37 red, 38-41 blue
        return CellSide.FAR;                       // 42-45
    }

    /** The 4 IDs of one cluster. */
    public static int[] clusterIds(Alliance a, CellSide s) {
        int first;
        if (a == Alliance.RED) first = s == CellSide.FAR ? 30 : 34;
        else first = s == CellSide.AUDIENCE ? 38 : 42;
        return new int[]{first, first + 1, first + 2, first + 3};
    }

    public static Alliance alliance(boolean isRed) {
        return isRed ? Alliance.RED : Alliance.BLUE;
    }
}
