package org.firstinspires.ftc.teamcode.frosty.vision;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;

import java.util.Collections;
import java.util.List;

/**
 * One camera result, with every timestamp converted to the Control Hub's monotonic clock.
 * Produced once per loop by {@code hw.LimelightSource}; consumers never touch the SDK result.
 *
 * <h3>Timestamps</h3>
 * <ul>
 *   <li>{@link #readNanos}: MonoClock when our loop read the result.</li>
 *   <li>{@link #receiptNanos}: estimated MonoClock when the SDK received the result
 *       = readNanos - staleness. (The SDK's staleness is a wall-clock difference
 *       {@code currentTimeMillis() - receipt}; over such short spans that is fine.)
 *       NOTE: the SDK's {@code getControlHubTimeStampNanos()} is wall-clock millis * 1e6,
 *       NOT monotonic, so it is never used for control.</li>
 *   <li>{@link #captureNanos}: estimated MonoClock when the image was captured
 *       = receiptNanos - (captureLatency + targetingLatency + transportLatency).
 *       The two latencies are reported by the camera; transport is a calibrated constant.
 *       Latency is counted ONCE here and nowhere else.</li>
 * </ul>
 * {@link #sourceStamp} is the camera's own timestamp (camera clock). It is used ONLY to spot
 * the same result being returned twice; it is never compared with hub time.
 */
public final class VisionFrame {

    /** One AprilTag in a frame. */
    public static final class TagSighting {
        public final int id;
        /** Degrees, + = tag RIGHT of crosshair. */
        public final double txDeg;
        /** Degrees, + = tag ABOVE crosshair. */
        public final double tyDeg;
        /** Percent of image. */
        public final double area;
        /**
         * Camera lens POSITION in the tag's frame, inches {x, y, z}, frosty tag convention
         * (+X right, +Y up, +Z out of the printed face; see {@code hw.LimelightSource}).
         * Null if the camera did not provide one. Only position is used: the camera's
         * reported rotation is not used until its axis convention is verified on Frosty.
         */
        public final double[] cameraPosInTag;

        public TagSighting(int id, double txDeg, double tyDeg, double area, double[] cameraPosInTag) {
            this.id = id;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.area = area;
            this.cameraPosInTag = cameraPosInTag == null ? null : cameraPosInTag.clone();
        }
    }

    /** One neural-detector ball detection in a frame. */
    public static final class BallSighting {
        public final double txDeg;
        public final double tyDeg;
        public final double area;
        public final String className;
        /** Detector's own score in 0..1. Not a calibrated probability. */
        public final double detectorScore;

        public BallSighting(double txDeg, double tyDeg, double area, String className, double detectorScore) {
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.area = area;
            this.className = className;
            this.detectorScore = detectorScore;
        }
    }

    public final boolean valid;
    /** Why the frame is unusable (null when valid). */
    public final String invalidReason;
    public final int pipeline;
    /** PipelineScheduler generation at read time; changes on every pipeline switch. */
    public final long generation;
    public final double sourceStamp;
    public final long readNanos;
    public final long receiptNanos;
    public final long captureNanos;
    public final double captureLatencyMs;
    public final double targetingLatencyMs;
    public final double stalenessMs;
    public final List<TagSighting> tags;
    public final List<BallSighting> balls;

    public VisionFrame(int pipeline, long generation, double sourceStamp, long readNanos,
                       double stalenessMs, double captureLatencyMs, double targetingLatencyMs,
                       double transportLatencyMs, List<TagSighting> tags, List<BallSighting> balls) {
        this.valid = true;
        this.invalidReason = null;
        this.pipeline = pipeline;
        this.generation = generation;
        this.sourceStamp = sourceStamp;
        this.readNanos = readNanos;
        this.stalenessMs = stalenessMs;
        this.captureLatencyMs = captureLatencyMs;
        this.targetingLatencyMs = targetingLatencyMs;
        this.receiptNanos = readNanos - msToNanos(stalenessMs);
        this.captureNanos = receiptNanos - msToNanos(captureLatencyMs + targetingLatencyMs + transportLatencyMs);
        this.tags = tags == null ? Collections.<TagSighting>emptyList() : Collections.unmodifiableList(tags);
        this.balls = balls == null ? Collections.<BallSighting>emptyList() : Collections.unmodifiableList(balls);
    }

    private VisionFrame(String reason, long readNanos, long generation) {
        this.valid = false;
        this.invalidReason = reason;
        this.pipeline = -1;
        this.generation = generation;
        this.sourceStamp = Double.NaN;
        this.readNanos = readNanos;
        this.receiptNanos = readNanos;
        this.captureNanos = readNanos;
        this.captureLatencyMs = Double.NaN;
        this.targetingLatencyMs = Double.NaN;
        this.stalenessMs = Double.NaN;
        this.tags = Collections.emptyList();
        this.balls = Collections.emptyList();
    }

    /** A "no usable data this loop" frame, with the reason (logged). */
    public static VisionFrame none(String reason, long readNanos, long generation) {
        return new VisionFrame(reason, readNanos, generation);
    }

    /** Age of the image at {@code nowNanos}, milliseconds. */
    public double ageMs(long nowNanos) {
        return (nowNanos - captureNanos) / (double) MonoClock.NANOS_PER_MS;
    }

    /** True when this is the same camera result as {@code other} (dedupe). */
    public boolean sameResultAs(VisionFrame other) {
        return other != null && valid && other.valid && pipeline == other.pipeline
                && Double.compare(sourceStamp, other.sourceStamp) == 0;
    }

    private static long msToNanos(double ms) {
        return (long) (ms * MonoClock.NANOS_PER_MS);
    }
}
