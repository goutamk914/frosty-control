package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.core.Frames;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;

/**
 * Decides whether one camera pose measurement may correct odometry, and says why not.
 * Checks run in a fixed order and the FIRST failure is the reason, so every rejection has
 * exactly one logged cause. Thresholds come from {@link Limits} (built from FrostyConfig).
 * <p>
 * Routine updates and relocalization are separate: a routine update rejects any
 * disagreement above {@code maxInnovationIn}; a relocalization (explicitly requested by the
 * driver/OpMode while the robot is still) accepts up to {@code relocMaxIn} and applies it
 * fully. A large error is therefore never applied silently by the routine path.
 */
public final class MeasurementGate {

    public enum Reason {
        ACCEPTED,
        MALFORMED,
        DUPLICATE,
        STALE,
        FROM_FUTURE,
        NO_HISTORY,
        OUT_OF_FIELD,
        TOO_FEW_TAGS,
        TOO_FAR,
        TAG_DISAGREEMENT,
        BAD_HEIGHT,
        ROBOT_MOVING,
        ROBOT_TURNING,
        INNOVATION_TOO_LARGE,
        HEADING_INNOVATION_TOO_LARGE,
        RELOC_TOO_LARGE,
        RATE_LIMITED
    }

    /** All thresholds, with units. */
    public static final class Limits {
        public final double maxAgeMs, minTags, maxTagDistIn, maxSpreadIn, maxZErrorIn;
        public final double maxSpeedInPerS, maxTurnDegPerS, maxInnovationIn, maxHeadingInnovationDeg;
        public final double relocMaxIn, minIntervalMs, fieldMarginIn;

        public Limits(double maxAgeMs, double minTags, double maxTagDistIn, double maxSpreadIn,
                      double maxZErrorIn, double maxSpeedInPerS, double maxTurnDegPerS,
                      double maxInnovationIn, double maxHeadingInnovationDeg, double relocMaxIn,
                      double minIntervalMs, double fieldMarginIn) {
            this.maxAgeMs = maxAgeMs;
            this.minTags = minTags;
            this.maxTagDistIn = maxTagDistIn;
            this.maxSpreadIn = maxSpreadIn;
            this.maxZErrorIn = maxZErrorIn;
            this.maxSpeedInPerS = maxSpeedInPerS;
            this.maxTurnDegPerS = maxTurnDegPerS;
            this.maxInnovationIn = maxInnovationIn;
            this.maxHeadingInnovationDeg = maxHeadingInnovationDeg;
            this.relocMaxIn = relocMaxIn;
            this.minIntervalMs = minIntervalMs;
            this.fieldMarginIn = fieldMarginIn;
        }
    }

    /** Result of one evaluation. Innovation = measured - predicted-at-capture (FIELD frame). */
    public static final class Decision {
        public final Reason reason;
        public final Pose2d predictedAtCapture;   // null when unavailable
        public final double innovX, innovY, innovHeading;
        public final boolean relocalization;

        Decision(Reason reason, Pose2d predicted, double ix, double iy, double ih, boolean reloc) {
            this.reason = reason;
            this.predictedAtCapture = predicted;
            this.innovX = ix;
            this.innovY = iy;
            this.innovHeading = ih;
            this.relocalization = reloc;
        }

        public boolean accepted() { return reason == Reason.ACCEPTED; }

        public double innovationIn() { return Math.hypot(innovX, innovY); }
    }

    private final Limits lim;
    private double lastStamp = Double.NaN;
    private long lastAppliedNanos = Long.MIN_VALUE;

    public MeasurementGate(Limits limits) {
        this.lim = limits;
    }

    /**
     * @param predicted   odometry pose at m.captureNanos from PoseHistory (null if not covered)
     * @param speedInPerS robot speed now (from odometry history)
     * @param turnDegPerS robot turn rate now
     * @param reloc       true when a relocalization was explicitly requested and the robot is still
     */
    public Decision evaluate(VisionPoseMeasurement m, Pose2d predicted, long nowNanos,
                             double speedInPerS, double turnDegPerS, boolean reloc) {
        if (m == null || !m.isFinite()) return reject(Reason.MALFORMED, predicted);
        if (!Double.isNaN(lastStamp) && Double.compare(m.sourceStamp, lastStamp) == 0)
            return reject(Reason.DUPLICATE, predicted);
        lastStamp = m.sourceStamp;
        double ageMs = (nowNanos - m.captureNanos) / (double) MonoClock.NANOS_PER_MS;
        if (ageMs < 0) return reject(Reason.FROM_FUTURE, predicted);
        if (ageMs > lim.maxAgeMs) return reject(Reason.STALE, predicted);
        if (predicted == null) return reject(Reason.NO_HISTORY, null);
        if (!Frames.insideField(m.pose.x, m.pose.y, lim.fieldMarginIn)) return reject(Reason.OUT_OF_FIELD, predicted);
        if (m.tagCount() < lim.minTags) return reject(Reason.TOO_FEW_TAGS, predicted);
        if (m.meanTagDistIn > lim.maxTagDistIn) return reject(Reason.TOO_FAR, predicted);
        if (m.spreadIn > lim.maxSpreadIn) return reject(Reason.TAG_DISAGREEMENT, predicted);
        if (Math.abs(m.zErrorIn) > lim.maxZErrorIn) return reject(Reason.BAD_HEIGHT, predicted);
        if (speedInPerS > lim.maxSpeedInPerS) return reject(Reason.ROBOT_MOVING, predicted);
        if (Math.abs(turnDegPerS) > lim.maxTurnDegPerS) return reject(Reason.ROBOT_TURNING, predicted);

        double ix = m.pose.x - predicted.x;
        double iy = m.pose.y - predicted.y;
        double ih = Angles.diff(m.pose.heading, predicted.heading);
        double dist = Math.hypot(ix, iy);
        if (reloc) {
            if (dist > lim.relocMaxIn) return new Decision(Reason.RELOC_TOO_LARGE, predicted, ix, iy, ih, true);
        } else {
            if (dist > lim.maxInnovationIn)
                return new Decision(Reason.INNOVATION_TOO_LARGE, predicted, ix, iy, ih, false);
            if (Math.abs(Math.toDegrees(ih)) > lim.maxHeadingInnovationDeg)
                return new Decision(Reason.HEADING_INNOVATION_TOO_LARGE, predicted, ix, iy, ih, false);
            if (lastAppliedNanos != Long.MIN_VALUE
                    && (nowNanos - lastAppliedNanos) / (double) MonoClock.NANOS_PER_MS < lim.minIntervalMs)
                return new Decision(Reason.RATE_LIMITED, predicted, ix, iy, ih, false);
        }
        return new Decision(Reason.ACCEPTED, predicted, ix, iy, ih, reloc);
    }

    /** Tell the gate a correction was actually applied (for rate limiting). */
    public void markApplied(long nowNanos) {
        lastAppliedNanos = nowNanos;
    }

    private static Decision reject(Reason r, Pose2d predicted) {
        return new Decision(r, predicted, Double.NaN, Double.NaN, Double.NaN, false);
    }
}
