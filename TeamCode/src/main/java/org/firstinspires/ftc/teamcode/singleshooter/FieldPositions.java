package org.firstinspires.ftc.teamcode.singleshooter;

import com.pedropathing.math.Pose;

/**
 * Field geometry for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * COORDINATES: Pedro field coordinates, inches, origin in the field corner, 0..144 on
 * both axes, heading in radians (0 = +X, CCW positive) — same convention DECODE used.
 *
 * Every pose is written ONCE for the BLUE alliance; red is derived with {@link #mirror}.
 * That assumes the BioBuzz field is mirrored left-right across x = 72 (as DECODE was).
 * TODO(field): confirm against the BioBuzz game manual field drawings, then fill in the
 * placeholder poses/tag IDs below by measuring on the practice field.
 */
public class FieldPositions {

    public static final double TILE = 24.0;
    public static final double FIELD_SIZE = 144.0;

    public static final double ROBOT_WIDTH = 18.0;
    public static final double ROBOT_LENGTH = 18.0;
    /** Half the robot diagonal — used to keep the robot body (not just its center) in bounds. */
    public static final double ROBOT_RADIUS =
            Math.sqrt(ROBOT_WIDTH * ROBOT_WIDTH + ROBOT_LENGTH * ROBOT_LENGTH) / 2.0;

    // ===== APRILTAGS =====
    // TODO(field): set to the scoring-target AprilTag IDs from the BioBuzz game manual.
    // -1 means "accept any visible tag" so vision is testable before the IDs are known.
    public static final int BLUE_GOAL_TAG_ID = -1;
    public static final int RED_GOAL_TAG_ID = -1;

    /** Blue-alliance poses. Placeholders — TODO(field) measure every one of these. */
    public static class Blue {
        public static final Pose START = new Pose(56, 8, Math.toRadians(90));
        /** Scoring target location (what odometry aims at if the tag isn't visible). */
        public static final Pose GOAL = new Pose(14, 130, Math.toRadians(135));
        /** Where the robot sits to score — must have a clear view of the goal tag. */
        public static final Pose SCORE = new Pose(48, 96, Math.toRadians(135));
        /**
         * Places to start a ball search from, tried in order (and cycled) whenever a
         * search comes up empty. Face the robot toward where balls are expected.
         */
        public static final Pose[] SCAN = {
                new Pose(40, 48, Math.toRadians(180)),
                new Pose(40, 24, Math.toRadians(180)),
                new Pose(60, 36, Math.toRadians(90)),
        };
        public static final Pose PARK = new Pose(36, 36, Math.toRadians(90));
        /**
         * Rectangle the ball chase may drive inside: {minX, maxX, minY, maxY}. The chase
         * refuses to drive further out once the robot's edge reaches a boundary, so it
         * can't follow a ball into a wall, the other alliance's side, or a no-go zone.
         * TODO(field): shrink to the legal area for autonomous.
         */
        public static final double[] COLLECT_BOUNDS = {6, 72, 6, 120};
    }

    /** Blue pose mirrored onto the red side of the field. */
    public static Pose mirror(Pose bluePose) {
        return new Pose(FIELD_SIZE - bluePose.x(), bluePose.y(), Math.PI - bluePose.heading());
    }

    /** {minX, maxX, minY, maxY} mirrored onto the red side of the field. */
    public static double[] mirrorBounds(double[] b) {
        return new double[]{FIELD_SIZE - b[1], FIELD_SIZE - b[0], b[2], b[3]};
    }

    // ===== Alliance-resolved accessors (use these from OpModes) =====

    public static Pose start(boolean isRed) { return pick(Blue.START, isRed); }
    public static Pose goal(boolean isRed) { return pick(Blue.GOAL, isRed); }
    public static Pose score(boolean isRed) { return pick(Blue.SCORE, isRed); }
    public static Pose park(boolean isRed) { return pick(Blue.PARK, isRed); }
    public static int goalTagId(boolean isRed) { return isRed ? RED_GOAL_TAG_ID : BLUE_GOAL_TAG_ID; }

    public static Pose[] scanPoses(boolean isRed) {
        Pose[] out = new Pose[Blue.SCAN.length];
        for (int i = 0; i < out.length; i++)
            out[i] = pick(Blue.SCAN[i], isRed);
        return out;
    }

    public static double[] collectBounds(boolean isRed) {
        return isRed ? mirrorBounds(Blue.COLLECT_BOUNDS) : Blue.COLLECT_BOUNDS.clone();
    }

    private static Pose pick(Pose bluePose, boolean isRed) {
        return isRed ? mirror(bluePose) : bluePose;
    }

    // ===== Goal-relative helpers =====

    public static double distanceToGoal(Pose pose, boolean isRed) {
        Pose goal = goal(isRed);
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    /** Field heading (radians) that points the robot's front at the alliance goal. */
    public static double headingToGoal(Pose pose, boolean isRed) {
        Pose goal = goal(isRed);
        return AlignmentCalculator.calculateHeadingToTarget(pose.x(), pose.y(), goal.x(), goal.y());
    }

    /** Signed heading error to the goal, radians, positive = turn left (CCW). */
    public static double headingErrorToGoal(Pose pose, boolean isRed) {
        return AlignmentCalculator.calculateHeadingError(pose.heading(), headingToGoal(pose, isRed));
    }
}
