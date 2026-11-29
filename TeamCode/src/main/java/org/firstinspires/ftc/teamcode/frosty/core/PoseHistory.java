package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Fixed-size ring buffer of timestamped odometry poses (FIELD frame), used to answer
 * "where did odometry think the robot was when this camera frame was CAPTURED?".
 * <p>
 * Timestamps are {@link MonoClock} nanoseconds on the Control Hub. Lookups interpolate
 * between the two samples around the requested time. A lookup older than the oldest sample,
 * or newer than the newest sample by more than {@code maxForwardNanos}, returns null: the
 * caller must treat that measurement as unusable rather than guess.
 * <p>
 * Size it to cover the longest camera delay you accept: at a 5 ms loop, 200 samples = 1 s.
 * Not thread-safe; call only from the OpMode loop thread.
 */
public final class PoseHistory {

    private final long[] times;
    private final Pose2d[] poses;
    private final long maxForwardNanos;
    private int head = 0;    // index of the next write
    private int size = 0;

    /**
     * @param capacity        number of samples kept
     * @param maxForwardNanos how far past the newest sample a lookup may be and still return
     *                        the newest sample (covers the sub-loop gap; keep it small)
     */
    public PoseHistory(int capacity, long maxForwardNanos) {
        if (capacity < 2) throw new IllegalArgumentException("capacity must be >= 2");
        times = new long[capacity];
        poses = new Pose2d[capacity];
        this.maxForwardNanos = maxForwardNanos;
    }

    /**
     * Record a sample. Samples must arrive in increasing time order; an out-of-order or
     * duplicate timestamp is ignored and returns false.
     */
    public boolean add(long tNanos, Pose2d pose) {
        if (pose == null || !pose.isFinite()) return false;
        if (size > 0 && tNanos <= times[indexOf(size - 1)]) return false;
        times[head] = tNanos;
        poses[head] = pose;
        head = (head + 1) % times.length;
        if (size < times.length) size++;
        return true;
    }

    public int size() { return size; }

    public Pose2d latest() { return size == 0 ? null : poses[indexOf(size - 1)]; }

    public long latestTime() { return size == 0 ? Long.MIN_VALUE : times[indexOf(size - 1)]; }

    public long oldestTime() { return size == 0 ? Long.MIN_VALUE : times[indexOf(0)]; }

    /** Interpolated pose at {@code tNanos}, or null when that time is not covered. */
    public Pose2d at(long tNanos) {
        if (size == 0) return null;
        long newest = times[indexOf(size - 1)];
        if (tNanos >= newest)
            return tNanos - newest <= maxForwardNanos ? poses[indexOf(size - 1)] : null;
        if (tNanos < times[indexOf(0)]) return null;
        // Binary search for the last sample with time <= tNanos.
        int lo = 0, hi = size - 1;
        while (lo < hi) {
            int mid = (lo + hi + 1) >>> 1;
            if (times[indexOf(mid)] <= tNanos) lo = mid; else hi = mid - 1;
        }
        int a = indexOf(lo), b = indexOf(lo + 1);
        double frac = (double) (tNanos - times[a]) / (double) (times[b] - times[a]);
        return Pose2d.interpolate(poses[a], poses[b], frac);
    }

    /**
     * Shift every stored pose by a field-frame correction, so that measurements captured
     * BEFORE a correction are compared in the same (corrected) frame as the current pose.
     * Without this, a delayed measurement would be compared to a pre-correction pose and
     * the same error would be corrected twice.
     * <p>
     * Exact for translation-only corrections. For a heading correction, past positions are
     * shifted but not rotated about the robot — a small-angle approximation that is fine for
     * the few-degree corrections the gate allows (documented in docs/frosty/PROJECT3).
     */
    public void shiftAll(double dx, double dy, double dHeading) {
        for (int i = 0; i < size; i++) {
            int k = indexOf(i);
            poses[k] = poses[k].plus(dx, dy, dHeading);
        }
    }

    public void clear() {
        head = 0;
        size = 0;
    }

    /** Physical index of the i-th oldest sample. */
    private int indexOf(int i) {
        int start = (head - size + times.length) % times.length;
        return (start + i) % times.length;
    }
}
