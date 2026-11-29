package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Coordinate frames used by the frosty package. Read docs/frosty/FRAMES.md for the diagram.
 *
 * <h3>FIELD (Pedro field frame) — the one frame every consumer shares</h3>
 * Inches. Origin at a field corner; x and y both run 0..144. Heading in radians, 0 along +X,
 * counter-clockwise positive, wrapped to (-PI, PI]. This is the frame Pedro's follower,
 * {@code FieldPositions}, the shooting assist, the ball tracker and the localization
 * corrector all use. Which physical corner is the origin is set by the team's existing
 * {@code FieldPositions} (blue poses, mirrored across x = 72 for red).
 * TODO(field): confirm the corner and axis directions against the BIOBUZZ field drawing
 * (manual section 9.4, figures 9-4/9-5) before trusting any field-frame landmark.
 *
 * <h3>ROBOT frame</h3>
 * Origin at the robot's center of rotation (the point Pedro tracks with the Pinpoint
 * offsets). +x forward, +y left, heading CCW. Inches.
 *
 * <h3>CAMERA frame (Limelight)</h3>
 * The Limelight reports tx (degrees, POSITIVE = target to the RIGHT of the crosshair) and
 * ty (degrees, POSITIVE = target ABOVE the crosshair). Our robot-frame bearing to a target is
 * therefore {@code -tx} (CCW positive). The camera's mounting pose on the robot is
 * {@code FrostyConfig.Camera} (forward, left, height, yaw, pitch) and must be MEASURED.
 *
 * <h3>FTC field frame (Limelight botpose)</h3>
 * Meters, origin at field center. Not used for control. {@link #ftcToField} converts it with
 * the transform the team used in DECODE; it is UNVERIFIED for BIOBUZZ and is only used for
 * logging the camera's own botpose next to ours.
 */
public final class Frames {

    public static final double FIELD_SIZE_IN = 144.0;
    public static final double FIELD_HALF_IN = 72.0;
    public static final double METERS_TO_INCHES = 39.3701;

    private Frames() {}

    /**
     * FTC (meters, field center, yaw) -> FIELD (inches, corner). Same mapping as the existing
     * {@code Limelight.localize()}: x_f = y_ftc + 72, y_f = 72 - x_ftc, heading_f = yaw - 90deg.
     * UNVERIFIED for BIOBUZZ.
     */
    public static Pose2d ftcToField(double xMeters, double yMeters, double yawRad) {
        return new Pose2d(
                yMeters * METERS_TO_INCHES + FIELD_HALF_IN,
                -xMeters * METERS_TO_INCHES + FIELD_HALF_IN,
                yawRad - Math.PI / 2);
    }

    /** True when a field position lies inside the 144 x 144 field, with a margin (inches). */
    public static boolean insideField(double x, double y, double margin) {
        return x >= margin && x <= FIELD_SIZE_IN - margin && y >= margin && y <= FIELD_SIZE_IN - margin;
    }

    /** Robot-frame bearing (radians, CCW positive) from a Limelight tx reading (degrees, right positive). */
    public static double bearingFromTx(double txDeg) {
        return Math.toRadians(-txDeg);
    }
}
