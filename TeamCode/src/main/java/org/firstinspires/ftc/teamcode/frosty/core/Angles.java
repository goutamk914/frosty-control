package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Angle helpers. Every angle inside the frosty package is RADIANS, counter-clockwise positive,
 * unless a name ends in {@code Deg}.
 */
public final class Angles {

    private static final double TWO_PI = 2 * Math.PI;

    private Angles() {}

    /** Wrap to (-PI, PI]. Works for any finite input, including many turns. */
    public static double wrap(double radians) {
        double a = radians % TWO_PI;          // (-2PI, 2PI)
        if (a <= -Math.PI) a += TWO_PI;
        else if (a > Math.PI) a -= TWO_PI;
        return a;
    }

    /** Shortest signed rotation from {@code from} to {@code to}, radians in (-PI, PI]. */
    public static double diff(double to, double from) {
        return wrap(to - from);
    }

    /** Interpolate along the shortest arc between two headings; t in [0, 1]. */
    public static double lerp(double a, double b, double t) {
        return wrap(a + diff(b, a) * t);
    }

    public static double toDeg(double radians) {
        return Math.toDegrees(radians);
    }

    public static double toRad(double degrees) {
        return Math.toRadians(degrees);
    }
}
