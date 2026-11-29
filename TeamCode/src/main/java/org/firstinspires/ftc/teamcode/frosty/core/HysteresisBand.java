package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Two-threshold "inside tolerance" test so a value hovering at one threshold cannot flip the
 * state every loop. The state becomes INSIDE when |error| &lt;= enter and only becomes OUTSIDE
 * again when |error| &gt; exit. Requires exit &gt;= enter.
 * <p>
 * Example: aim enter 1.5 deg, exit 2.5 deg. Error 1.4 -> inside; 2.0 -> still inside;
 * 2.6 -> outside; 2.0 -> still outside; 1.5 -> inside.
 */
public final class HysteresisBand {

    private final double enter;
    private final double exit;
    private boolean inside = false;

    public HysteresisBand(double enter, double exit) {
        if (enter < 0 || exit < enter) throw new IllegalArgumentException("need 0 <= enter <= exit");
        this.enter = enter;
        this.exit = exit;
    }

    /** Update with this loop's error (NaN counts as outside). Returns the new state. */
    public boolean update(double error) {
        if (Double.isNaN(error)) {
            inside = false;
            return false;
        }
        double a = Math.abs(error);
        if (inside) {
            if (a > exit) inside = false;
        } else if (a <= enter) {
            inside = true;
        }
        return inside;
    }

    public boolean isInside() { return inside; }

    public void reset() { inside = false; }
}
