package org.firstinspires.ftc.teamcode.frosty.vision;

import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;

/**
 * What the camera currently says about OUR alliance's HIVE (Project 1 vision output).
 *
 * <h3>States</h3>
 * <ul>
 *   <li>READY — our CELL cluster has been seen in the same place (same cluster, no
 *       motion evidence) for at least the calibrated number of frames AND time.</li>
 *   <li>MOVING — positive evidence of motion within the hold time: the visible cluster
 *       changed (tip), or the cluster's vertical angle jumped/changed faster than the
 *       calibrated rate while the robot was not turning fast.</li>
 *   <li>UNKNOWN — we cannot claim either: brief dropout, both clusters visible, robot
 *       turning too fast to judge, or still accumulating consistent frames. A missed
 *       detection is NEVER reported as a tip.</li>
 *   <li>LOST — no detection for longer than the lost timeout.</li>
 * </ul>
 * "Confidence" here is only {@link #consistentFrames} and {@link #consistentMs}: how many
 * frames / how long the observation has been consistent. It is not a probability.
 */
public final class HiveObservation {

    public enum State { READY, MOVING, UNKNOWN, LOST }

    public final long tNanos;
    /** Capture time of the frame the target data came from (Long.MIN_VALUE if never seen). */
    public final long captureNanos;
    /** A fresh, unambiguous detection of our CELL cluster. */
    public final boolean targetValid;
    /**
     * Turn needed AT CAPTURE TIME to face the CELL cluster, degrees, CCW positive, robot frame,
     * including the calibrated camera tx offset. NaN when !targetValid. Use
     * {@link #aimErrorNowDeg} to account for rotation since capture.
     */
    public final double aimErrorAtCaptureDeg;
    public final double tyDeg;
    public final int tagCount;
    public final double ageMs;
    public final State state;
    /** Visible (assumed upward) CELL side; null when ambiguous/never seen. Valid as rest state only in READY. */
    public final CellSide visibleSide;
    public final int consistentFrames;
    public final double consistentMs;
    /** Human-readable reason for the state (logged). */
    public final String evidence;

    public HiveObservation(long tNanos, long captureNanos, boolean targetValid, double aimErrorAtCaptureDeg,
                           double tyDeg, int tagCount, double ageMs, State state, CellSide visibleSide,
                           int consistentFrames, double consistentMs, String evidence) {
        this.tNanos = tNanos;
        this.captureNanos = captureNanos;
        this.targetValid = targetValid;
        this.aimErrorAtCaptureDeg = aimErrorAtCaptureDeg;
        this.tyDeg = tyDeg;
        this.tagCount = tagCount;
        this.ageMs = ageMs;
        this.state = state;
        this.visibleSide = visibleSide;
        this.consistentFrames = consistentFrames;
        this.consistentMs = consistentMs;
        this.evidence = evidence;
    }

    /**
     * Aim error now: the error at capture minus how far the robot has turned since then
     * (odometry headings, radians). Without this, a 50 ms-old frame plus a fast turn would
     * make the assist overshoot.
     */
    public double aimErrorNowDeg(double headingNowRad, double headingAtCaptureRad) {
        if (!targetValid) return Double.NaN;
        return aimErrorAtCaptureDeg - Math.toDegrees(Angles.diff(headingNowRad, headingAtCaptureRad));
    }

    /** HIVE rest state for Project 3: the up side, only while READY. */
    public CellSide restingUpSide() {
        return state == State.READY ? visibleSide : null;
    }
}
