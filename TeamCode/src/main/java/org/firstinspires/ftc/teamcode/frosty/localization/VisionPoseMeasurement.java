package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;

/**
 * Robot field pose computed from one camera frame, plus the quality indicators the gate uses.
 * Every number here is something we can actually compute from the frame; there is no
 * "confidence" score.
 */
public final class VisionPoseMeasurement {

    /** Hub monotonic time the image was captured (see VisionFrame). */
    public final long captureNanos;
    public final long receiptNanos;
    /** Camera's own stamp, for duplicate detection only. */
    public final double sourceStamp;
    /** Robot center pose, FIELD frame. Mean of the per-tag solutions. */
    public final Pose2d pose;
    public final int[] tagIds;
    /** Mean straight-line camera-to-tag distance, inches. */
    public final double meanTagDistIn;
    /** Largest distance of any per-tag solution from the mean, inches (0 with one tag). */
    public final double spreadIn;
    /** Mean solved robot-origin height above the tiles, inches. Should be ~0; large = bad geometry. */
    public final double zErrorIn;
    /** Heading came from a full 3D tag pose (it is observable). Applying it is a separate setting. */
    public final boolean headingObservable;

    public VisionPoseMeasurement(long captureNanos, long receiptNanos, double sourceStamp, Pose2d pose,
                                 int[] tagIds, double meanTagDistIn, double spreadIn, double zErrorIn,
                                 boolean headingObservable) {
        this.captureNanos = captureNanos;
        this.receiptNanos = receiptNanos;
        this.sourceStamp = sourceStamp;
        this.pose = pose;
        this.tagIds = tagIds.clone();
        this.meanTagDistIn = meanTagDistIn;
        this.spreadIn = spreadIn;
        this.zErrorIn = zErrorIn;
        this.headingObservable = headingObservable;
    }

    public int tagCount() { return tagIds.length; }

    public boolean isFinite() {
        return pose != null && pose.isFinite() && !Double.isNaN(meanTagDistIn) && !Double.isNaN(spreadIn)
                && !Double.isNaN(zErrorIn);
    }
}
