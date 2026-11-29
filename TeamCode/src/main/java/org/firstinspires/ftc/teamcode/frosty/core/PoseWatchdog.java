package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Detects a FROZEN pose (e.g. a stalled Pinpoint I2C read keeps returning the last value).
 * A pose that stops changing is only suspicious while the robot is being commanded to move;
 * a robot standing still legitimately reports the same pose. Call {@link #update} every loop.
 */
public final class PoseWatchdog {

    private final long staleNanos;
    private Pose2d last;
    private long lastChange = Long.MIN_VALUE;

    public PoseWatchdog(long staleNanos) {
        this.staleNanos = staleNanos;
    }

    public void update(long now, Pose2d pose) {
        if (pose == null || !pose.isFinite()) return;
        if (last == null || !pose.equals(last)) {
            last = pose;
            lastChange = now;
        }
    }

    /**
     * @param expectMotion true while a controller is commanding the robot to move
     * @return false when the pose is unusable (never seen, non-finite) or frozen while moving
     */
    public boolean fresh(long now, Pose2d pose, boolean expectMotion) {
        if (pose == null || !pose.isFinite() || lastChange == Long.MIN_VALUE) return false;
        return !expectMotion || now - lastChange <= staleNanos;
    }
}
