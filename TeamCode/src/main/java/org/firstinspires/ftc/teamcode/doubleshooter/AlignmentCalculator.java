package org.firstinspires.ftc.teamcode.doubleshooter;

/**
 * Calculates target headings for aligning the robot to face a goal.
 * Pure math (no hardware) — unit tested in src/test. Use with Pedro's follower.hold(pose).
 *
 * COORDINATE SYSTEM:
 * - 0 radians = East (+X direction)
 * - PI/2 radians = North (+Y direction)
 * - Positive angles = counter-clockwise
 *
 * USAGE WITH PEDRO PATHING:
 *   double targetHeading = AlignmentCalculator.calculateHeadingToTarget(robotX, robotY, goalX, goalY);
 *   follower.hold(new Pose(currentX, currentY, targetHeading));
 */
public class AlignmentCalculator {

    /**
     * Calculate the heading angle to face a target position from current position.
     * This is the primary method - returns heading for Pedro Pathing's hold().
     *
     * @param currentX current robot X position
     * @param currentY current robot Y position
     * @param targetX target X position
     * @param targetY target Y position
     * @return heading in radians to face the target (0=East, PI/2=North)
     */
    public static double calculateHeadingToTarget(double currentX, double currentY,
                                                   double targetX, double targetY) {
        double dx = targetX - currentX;
        double dy = targetY - currentY;
        return Math.atan2(dy, dx);
    }

    /**
     * Normalize an angle to the range [-PI, PI].
     *
     * @param angle angle in radians
     * @return normalized angle in radians
     */
    public static double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    /**
     * Calculate the heading error between current heading and target heading.
     * Useful for debug telemetry. Returns shortest rotation needed.
     *
     * @param currentHeading current robot heading in radians
     * @param targetHeading desired heading in radians
     * @return heading error in radians (positive = turn left/CCW)
     */
    public static double calculateHeadingError(double currentHeading, double targetHeading) {
        return normalizeAngle(targetHeading - currentHeading);
    }

    /**
     * Result class for debug telemetry showing alignment details.
     */
    public static class AlignmentResult {
        public final double targetHeading;
        public final double currentHeading;
        public final double headingError;

        public AlignmentResult(double targetHeading, double currentHeading, double headingError) {
            this.targetHeading = targetHeading;
            this.currentHeading = currentHeading;
            this.headingError = headingError;
        }

        public double getTargetHeadingDegrees() {
            return Math.toDegrees(targetHeading);
        }

        public double getCurrentHeadingDegrees() {
            return Math.toDegrees(currentHeading);
        }

        public double getHeadingErrorDegrees() {
            return Math.toDegrees(headingError);
        }

        @Override
        public String toString() {
            return String.format("Target: %.1f°, Current: %.1f°, Error: %.1f°",
                    getTargetHeadingDegrees(), getCurrentHeadingDegrees(), getHeadingErrorDegrees());
        }
    }

    /**
     * Calculate alignment details for debug telemetry.
     */
    public static AlignmentResult calculateAlignment(double robotX, double robotY,
                                                      double robotHeading,
                                                      double goalX, double goalY) {
        double targetHeading = calculateHeadingToTarget(robotX, robotY, goalX, goalY);
        double headingError = calculateHeadingError(robotHeading, targetHeading);
        return new AlignmentResult(targetHeading, robotHeading, headingError);
    }
}
