package org.firstinspires.ftc.teamcode.frosty.collection;

import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;

/**
 * Where adaptive collection is ALLOWED to drive. This is not obstacle avoidance: Frosty does
 * not sense obstacles. It limits motion to one verified rectangular corridor (field-legal for
 * our alliance in AUTO, measured on a practice field) and keeps the whole robot footprint
 * (a circle of radius = half-diagonal) out of a keep-out circle around the HIVE frame.
 * Straight-line approaches are checked by sampling the segment.
 * <p>
 * The intake is at the robot's front: to collect a ball the robot must face it and stop with
 * the intake mouth at the ball, so the "approach pose" is the ball position minus the intake
 * offset along the approach direction.
 */
public final class CollectionGeometry {

    private static final double SAMPLE_STEP_IN = 2.0;
    /** The first part of a segment may still be outside (robot starting against a wall). */
    private static final double START_GRACE_IN = 6.0;

    private final double minX, maxX, minY, maxY;
    private final double hiveX, hiveY, keepout;
    private final double robotRadius, intakeForward;

    /**
     * @param bounds        {minX, maxX, minY, maxY}, field inches — the verified corridor
     * @param hiveKeepout   radius of the HIVE frame keep-out circle (frame + margin), inches
     */
    public CollectionGeometry(double[] bounds, double hiveX, double hiveY, double hiveKeepout,
                              double robotRadius, double intakeForward) {
        this.minX = bounds[0];
        this.maxX = bounds[1];
        this.minY = bounds[2];
        this.maxY = bounds[3];
        this.hiveX = hiveX;
        this.hiveY = hiveY;
        this.keepout = hiveKeepout;
        this.robotRadius = robotRadius;
        this.intakeForward = intakeForward;
    }

    /** Whole robot footprint inside the corridor and clear of the HIVE keep-out. */
    public boolean robotFits(double x, double y) {
        return x - robotRadius >= minX && x + robotRadius <= maxX
                && y - robotRadius >= minY && y + robotRadius <= maxY
                && Math.hypot(x - hiveX, y - hiveY) >= keepout + robotRadius;
    }

    public boolean pointInCorridor(double x, double y) {
        return x >= minX && x <= maxX && y >= minY && y <= maxY && Math.hypot(x - hiveX, y - hiveY) >= keepout;
    }

    /** Straight drive from a to b keeps the footprint legal (after a short start grace). */
    public boolean segmentClear(Pose2d a, Pose2d b) {
        double len = a.distanceTo(b);
        int n = Math.max(1, (int) Math.ceil(len / SAMPLE_STEP_IN));
        for (int i = 0; i <= n; i++) {
            double f = i / (double) n;
            if (f * len < START_GRACE_IN && i < n) continue;
            if (!robotFits(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f)) return false;
        }
        return true;
    }

    /** Pose that puts the intake mouth on the ball while facing it from the robot's side. */
    public Pose2d approachPose(Pose2d robot, double bx, double by) {
        double h = Math.atan2(by - robot.y, bx - robot.x);
        return new Pose2d(bx - intakeForward * Math.cos(h), by - intakeForward * Math.sin(h), h);
    }

    /** Null when the ball can be approached; otherwise the reason it cannot. */
    public String infeasibility(Pose2d robot, double bx, double by) {
        if (!pointInCorridor(bx, by)) return "ball_outside_corridor";
        Pose2d ap = approachPose(robot, bx, by);
        if (!robotFits(ap.x, ap.y)) return "approach_pose_not_legal";
        if (!segmentClear(robot, ap)) return "path_leaves_corridor";
        return null;
    }

    public double intakeForward() { return intakeForward; }
}
