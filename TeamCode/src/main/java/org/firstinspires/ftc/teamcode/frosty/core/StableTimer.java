package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * "Has this condition been true continuously for at least D?" — the dwell check used before
 * any automated action (e.g. feeding only after aim + flywheel have both been good for a
 * calibrated interval). Any false sample restarts the dwell.
 */
public final class StableTimer {

    private final long requiredNanos;
    private long trueSince = Long.MIN_VALUE;   // MIN_VALUE = currently false

    public StableTimer(long requiredNanos) {
        if (requiredNanos < 0) throw new IllegalArgumentException("requiredNanos < 0");
        this.requiredNanos = requiredNanos;
    }

    /** Feed the condition for this loop; returns true once it has held for the required time. */
    public boolean update(boolean condition, long nowNanos) {
        if (!condition) {
            trueSince = Long.MIN_VALUE;
            return false;
        }
        if (trueSince == Long.MIN_VALUE) trueSince = nowNanos;
        return nowNanos - trueSince >= requiredNanos;
    }

    /** How long the condition has held, nanoseconds (0 while false). */
    public long heldNanos(long nowNanos) {
        return trueSince == Long.MIN_VALUE ? 0 : nowNanos - trueSince;
    }

    public void reset() {
        trueSince = Long.MIN_VALUE;
    }
}
