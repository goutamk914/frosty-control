package org.firstinspires.ftc.teamcode.frosty.collection;

/**
 * Converts a ball detection (tx, ty from the Limelight detector) into a ROBOT-frame floor
 * position, accounting for the ball's own height.
 * <p>
 * The center of a ball is NOT on the floor: it is one radius above it. We cast the camera
 * ray through (tx, ty), rotate it by the camera's measured pitch and yaw, and intersect it with
 * the horizontal plane at height = ball radius. Then we add the camera's mount offset.
 * <pre>
 *   camera ray (x fwd, y left, z up) = (1, -tan tx, tan ty)        (tx right+, ty up+)
 *   pitched:  x' = x cos p - z sin p ;  z' = x sin p + z cos p       (p = pitch, up+)
 *   yawed:    rotate (x', y) by camera yaw
 *   hit plane z = r - h  ->  t = (r - h) / z'  (needs z' < 0: ray must point down)
 * </pre>
 * OPERATING LIMITS (documented, enforced): flat floor; ball resting on the floor; bounding-box
 * center taken as ball center; lens distortion ignored; rays shallower than
 * {@code minDepressionDeg} below horizontal are rejected (range error explodes); ranges
 * beyond {@code maxRangeIn} are rejected. These assumptions must be checked against
 * measured ball positions (docs/frosty/PROJECT2.md, "Projection check").
 */
public final class BallProjector {

    /** Projection result; ok=false carries the reason. */
    public static final class Result {
        public final boolean ok;
        public final String reason;
        /** Robot frame, inches: forward, left. */
        public final double xRobot, yRobot, rangeIn;

        Result(boolean ok, String reason, double x, double y, double range) {
            this.ok = ok;
            this.reason = reason;
            this.xRobot = x;
            this.yRobot = y;
            this.rangeIn = range;
        }
    }

    private final double camFwd, camLeft, camHeight, camYaw, camPitch;
    private final double minDepressionRad, maxRangeIn;

    public BallProjector(double camFwdIn, double camLeftIn, double camHeightIn, double camYawRad,
                         double camPitchRad, double minDepressionDeg, double maxRangeIn) {
        this.camFwd = camFwdIn;
        this.camLeft = camLeftIn;
        this.camHeight = camHeightIn;
        this.camYaw = camYawRad;
        this.camPitch = camPitchRad;
        this.minDepressionRad = Math.toRadians(minDepressionDeg);
        this.maxRangeIn = maxRangeIn;
    }

    public Result project(double txDeg, double tyDeg, double ballRadiusIn) {
        if (Double.isNaN(txDeg) || Double.isNaN(tyDeg) || !(ballRadiusIn > 0))
            return fail("malformed");
        if (ballRadiusIn >= camHeight) return fail("ball_center_above_camera");
        double x = 1, y = -Math.tan(Math.toRadians(txDeg)), z = Math.tan(Math.toRadians(tyDeg));
        double xp = x * Math.cos(camPitch) - z * Math.sin(camPitch);
        double zp = x * Math.sin(camPitch) + z * Math.cos(camPitch);
        double horiz = Math.hypot(xp, y);
        double depression = Math.atan2(-zp, horiz);
        if (depression < minDepressionRad) return fail("ray_too_shallow");
        double t = (ballRadiusIn - camHeight) / zp;     // zp < 0 here, so t > 0
        double cx = t * xp, cy = t * y;                  // camera-horizontal frame, before yaw
        double range = Math.hypot(cx, cy);
        if (range > maxRangeIn) return fail("beyond_max_range");
        double c = Math.cos(camYaw), s = Math.sin(camYaw);
        return new Result(true, null, camFwd + cx * c - cy * s, camLeft + cx * s + cy * c, range);
    }

    private static Result fail(String why) {
        return new Result(false, why, Double.NaN, Double.NaN, Double.NaN);
    }
}
