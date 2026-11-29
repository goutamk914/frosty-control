package org.firstinspires.ftc.teamcode.frosty.core;

import java.util.Locale;

/**
 * Immutable planar pose.
 * <p>
 * When used as a FIELD pose it is in the Pedro field frame (see {@link Frames}): inches,
 * origin at a field corner, heading radians CCW from +X. When used as a ROBOT-RELATIVE
 * offset, x is forward, y is left, heading CCW from robot-forward. The meaning is given by
 * the variable name; this class does not track frames itself.
 * <p>
 * Kept separate from {@code com.pedropathing.math.Pose} so the pure logic and its unit tests
 * do not depend on Pedro. {@code hw.PedroAdapters} converts between the two.
 */
public final class Pose2d {

    public static final Pose2d ZERO = new Pose2d(0, 0, 0);

    public final double x;
    public final double y;
    /** Radians, always wrapped to (-PI, PI]. */
    public final double heading;

    public Pose2d(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = Angles.wrap(heading);
    }

    public boolean isFinite() {
        return !Double.isNaN(x) && !Double.isInfinite(x)
                && !Double.isNaN(y) && !Double.isInfinite(y)
                && !Double.isNaN(heading) && !Double.isInfinite(heading);
    }

    /**
     * Treat {@code local} as an offset in THIS pose's frame and return it in the parent frame.
     * Example: {@code robotField.transform(cameraOnRobot)} gives the camera's field pose.
     */
    public Pose2d transform(Pose2d local) {
        double c = Math.cos(heading), s = Math.sin(heading);
        return new Pose2d(
                x + local.x * c - local.y * s,
                y + local.x * s + local.y * c,
                heading + local.heading);
    }

    /** Inverse of {@link #transform}: express {@code other} (parent frame) in THIS pose's frame. */
    public Pose2d relative(Pose2d other) {
        double dx = other.x - x, dy = other.y - y;
        double c = Math.cos(heading), s = Math.sin(heading);
        return new Pose2d(dx * c + dy * s, -dx * s + dy * c, other.heading - heading);
    }

    /** The pose P such that {@code this.transform(P) == ZERO}: the inverse transform. */
    public Pose2d inverse() {
        return relative(ZERO);
    }

    public double distanceTo(Pose2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    public Pose2d withHeading(double newHeading) {
        return new Pose2d(x, y, newHeading);
    }

    /** Add a field-frame offset: x+dx, y+dy, heading+dHeading. */
    public Pose2d plus(double dx, double dy, double dHeading) {
        return new Pose2d(x + dx, y + dy, heading + dHeading);
    }

    /** Linear interpolation of position, shortest-arc interpolation of heading; t in [0, 1]. */
    public static Pose2d interpolate(Pose2d a, Pose2d b, double t) {
        return new Pose2d(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, Angles.lerp(a.heading, b.heading, t));
    }

    @Override
    public boolean equals(Object o) {
        if (!(o instanceof Pose2d)) return false;
        Pose2d p = (Pose2d) o;
        return Double.compare(p.x, x) == 0 && Double.compare(p.y, y) == 0
                && Double.compare(p.heading, heading) == 0;
    }

    @Override
    public int hashCode() {
        long h = Double.doubleToLongBits(x) * 31 + Double.doubleToLongBits(y);
        h = h * 31 + Double.doubleToLongBits(heading);
        return (int) (h ^ (h >>> 32));
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f, %.1f deg)", x, y, Math.toDegrees(heading));
    }
}
