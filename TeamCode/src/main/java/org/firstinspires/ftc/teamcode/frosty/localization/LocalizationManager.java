package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.core.PoseHistory;
import org.firstinspires.ftc.teamcode.frosty.core.StableTimer;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;

import java.util.ArrayList;
import java.util.List;

/**
 * Project 3: keeps the ONE pose every consumer uses (Pedro, shooting assist, collection,
 * field-centric driving) consistent, while optionally correcting it with camera measurements.
 *
 * <h3>Estimator (deliberately simple)</h3>
 * Odometry (Pinpoint, through Pedro) is the prediction. For an accepted measurement we
 * compare it with odometry's pose AT CAPTURE TIME (from {@link PoseHistory}), and move the
 * CURRENT pose by {@code gain * (measured - predicted)}. This is a fixed-gain correction
 * (a complementary filter), not a Kalman filter: we have no measured noise model to justify
 * covariances, so we do not invent them. The gains are set from replayed real logs
 * (docs/frosty/PROJECT3.md). Heading gain defaults to 0.
 *
 * <h3>How the correction reaches every consumer</h3>
 * Through {@link PoseIO#setPose}, which the OpMode wires to {@code follower.setPose()}.
 * VERIFIED from the installed Pedro 3.0.1 bytecode: {@code PinpointLocalizer.setPose} calls
 * {@code GoBildaPinpointDriver.setPosition}, i.e. it rewrites the Pinpoint's internal position
 * estimate (encoders are not reset). That is required for Pedro's path following to use the
 * corrected pose. Corrections are rate-limited because each one is an I2C write.
 * The history is shifted by the same amount so a later, older-captured measurement is not
 * compared against pre-correction poses (no double application).
 *
 * <h3>Modes</h3>
 * ODOMETRY_ONLY (measurements logged, not evaluated), LOG_ONLY (evaluated and logged with
 * the correction it WOULD apply, nothing applied), CORRECT. CORRECT is only reachable when
 * {@link #effectiveMode} finds no blockers.
 */
public final class LocalizationManager {

    public enum Mode { ODOMETRY_ONLY, LOG_ONLY, CORRECT }

    /** Writes a corrected pose into the localizer every consumer reads (Pedro follower). */
    public interface PoseIO {
        void setPose(Pose2d pose);
    }

    /** Told about every APPLIED correction (e.g. collection pauses/replans on big ones). */
    public interface CorrectionListener {
        void onCorrection(long nowNanos, double dx, double dy, double dHeading);
    }

    /** Gains, from FrostyConfig.Loc. */
    public static final class Gains {
        public final double xy, heading, relocStillMs;

        public Gains(double xy, double heading, double relocStillMs) {
            this.xy = xy;
            this.heading = heading;
            this.relocStillMs = relocStillMs;
        }
    }

    private static final long ODOM_LOG_PERIOD_NANOS = 20 * MonoClock.NANOS_PER_MS;  // 50 Hz
    private static final long RATE_WINDOW_NANOS = 100 * MonoClock.NANOS_PER_MS;
    private static final long RELOC_REQUEST_TIMEOUT_NANOS = 2 * MonoClock.NANOS_PER_S;
    private static final double STILL_SPEED_IN_PER_S = 1.0;
    private static final double STILL_TURN_DEG_PER_S = 2.0;

    private final Mode mode;
    private final PoseHistory history;
    private final MeasurementGate gate;
    private final Gains gains;
    private final PoseIO io;
    private final EventLog log;
    private final List<CorrectionListener> listeners = new ArrayList<>();
    private final StableTimer still;

    private long lastOdomLog = Long.MIN_VALUE;
    private long relocRequestedAt = Long.MIN_VALUE;
    private double speed = 0, turnRate = 0;
    private long measSeq = 0;
    private int accepted = 0, rejected = 0;
    private MeasurementGate.Decision lastDecision;
    /** Sum of every applied correction, so raw odometry = logged pose - offset. */
    private double offX = 0, offY = 0, offH = 0;

    public LocalizationManager(Mode mode, PoseHistory history, MeasurementGate gate, Gains gains,
                               PoseIO io, EventLog log) {
        this.mode = mode;
        this.history = history;
        this.gate = gate;
        this.gains = gains;
        this.io = io;
        this.log = log;
        this.still = new StableTimer((long) (gains.relocStillMs * MonoClock.NANOS_PER_MS));
    }

    /** CORRECT is downgraded to LOG_ONLY while anything blocks it; the blockers are logged. */
    public static Mode effectiveMode(Mode requested, List<String> blockers) {
        if (requested == Mode.CORRECT && !blockers.isEmpty()) return Mode.LOG_ONLY;
        return requested;
    }

    public void addListener(CorrectionListener l) {
        listeners.add(l);
    }

    /** Call every loop, right after follower.update(), with follower.pose(). */
    public void recordOdometry(long nowNanos, Pose2d odom) {
        Pose2d past = history.at(nowNanos - RATE_WINDOW_NANOS);
        history.add(nowNanos, odom);
        if (past != null) {
            double dt = RATE_WINDOW_NANOS / (double) MonoClock.NANOS_PER_S;
            speed = past.distanceTo(odom) / dt;
            turnRate = Math.toDegrees(Angles.diff(odom.heading, past.heading)) / dt;
        }
        still.update(speed < STILL_SPEED_IN_PER_S && Math.abs(turnRate) < STILL_TURN_DEG_PER_S, nowNanos);
        if (lastOdomLog == Long.MIN_VALUE || nowNanos - lastOdomLog >= ODOM_LOG_PERIOD_NANOS) {
            lastOdomLog = nowNanos;
            log.emit(LogEvent.of("loc_odom", nowNanos).put("x", odom.x).put("y", odom.y)
                    .put("h_deg", Math.toDegrees(odom.heading)).put("speed", speed).put("turn_dps", turnRate)
                    .put("off_x", offX).put("off_y", offY).put("off_h_deg", Math.toDegrees(offH)));
        }
    }

    /** Arm a one-shot relocalization (driver button). Applies only once the robot is still. */
    public void requestRelocalize(long nowNanos) {
        relocRequestedAt = nowNanos;
        log.emit(LogEvent.of("loc_reloc_request", nowNanos));
    }

    public boolean relocalizePending(long nowNanos) {
        return relocRequestedAt != Long.MIN_VALUE && nowNanos - relocRequestedAt < RELOC_REQUEST_TIMEOUT_NANOS;
    }

    /** Process one measurement (or a solver failure, logged with its reason). */
    public MeasurementGate.Decision onMeasurement(VisionPoseMeasurement m, long nowNanos) {
        long seq = measSeq++;
        logMeasurement(seq, m, nowNanos);
        if (mode == Mode.ODOMETRY_ONLY) return null;

        // Stillness is tracked from odometry in recordOdometry(); here we only read it.
        boolean reloc = relocalizePending(nowNanos)
                && still.heldNanos(nowNanos) >= (long) (gains.relocStillMs * MonoClock.NANOS_PER_MS);
        Pose2d predicted = history.at(m.captureNanos);
        MeasurementGate.Decision d = gate.evaluate(m, predicted, nowNanos, speed, turnRate, reloc);
        lastDecision = d;

        // Relocalization applies the full position error; heading always uses the heading gain
        // (0 by default), because heading observability has not been shown on Frosty.
        double gXY = d.relocalization ? 1.0 : gains.xy;
        double gH = gains.heading;
        double dx = d.accepted() ? gXY * d.innovX : 0;
        double dy = d.accepted() ? gXY * d.innovY : 0;
        double dh = d.accepted() && m.headingObservable ? gH * d.innovHeading : 0;
        boolean apply = d.accepted() && mode == Mode.CORRECT;

        Pose2d current = history.latest();
        Pose2d result = current;
        if (apply && current != null) {
            result = current.plus(dx, dy, dh);
            io.setPose(result);
            history.shiftAll(dx, dy, dh);
            gate.markApplied(nowNanos);
            offX += dx;
            offY += dy;
            offH += dh;
            if (d.relocalization) relocRequestedAt = Long.MIN_VALUE;
            for (CorrectionListener l : listeners) l.onCorrection(nowNanos, dx, dy, dh);
        }
        if (d.accepted()) accepted++; else rejected++;
        logDecision(seq, d, apply, dx, dy, dh, result, nowNanos);
        return d;
    }

    /** Log a frame that produced no measurement (solver reason), so rejections are complete. */
    public void onNoMeasurement(String reason, long captureNanos, long nowNanos) {
        log.emit(LogEvent.of("loc_meas", nowNanos).put("seq", measSeq++).put("ok", false)
                .put("reason", reason).put("capture_ns", captureNanos));
    }

    private void logMeasurement(long seq, VisionPoseMeasurement m, long now) {
        log.emit(LogEvent.of("loc_meas", now).put("seq", seq).put("ok", true)
                .put("capture_ns", m.captureNanos).put("receipt_ns", m.receiptNanos)
                .put("age_ms", (now - m.captureNanos) / (double) MonoClock.NANOS_PER_MS)
                .put("stamp", m.sourceStamp)
                .put("x", m.pose.x).put("y", m.pose.y).put("h_deg", Math.toDegrees(m.pose.heading))
                .putRaw("tags", LogEvent.intArray(m.tagIds)).put("dist_in", m.meanTagDistIn)
                .put("spread_in", m.spreadIn).put("z_in", m.zErrorIn)
                .put("heading_observable", m.headingObservable));
    }

    private void logDecision(long seq, MeasurementGate.Decision d, boolean applied, double dx, double dy,
                             double dh, Pose2d result, long now) {
        LogEvent e = LogEvent.of("loc_decision", now).put("meas_seq", seq).put("mode", mode.name())
                .put("reason", d.reason.name()).put("accepted", d.accepted()).put("reloc", d.relocalization)
                .put("applied", applied).put("speed", speed).put("turn_dps", turnRate)
                .put("innov_x", d.innovX).put("innov_y", d.innovY)
                .put("innov_h_deg", Math.toDegrees(d.innovHeading))
                .put("corr_x", dx).put("corr_y", dy).put("corr_h_deg", Math.toDegrees(dh));
        if (d.predictedAtCapture != null)
            e.put("pred_x", d.predictedAtCapture.x).put("pred_y", d.predictedAtCapture.y)
                    .put("pred_h_deg", Math.toDegrees(d.predictedAtCapture.heading));
        if (result != null)
            e.put("pose_x", result.x).put("pose_y", result.y).put("pose_h_deg", Math.toDegrees(result.heading));
        log.emit(e);
    }

    public Mode mode() { return mode; }

    public Pose2d pose() { return history.latest(); }

    /** Odometry pose (in the corrected frame) at a past capture time, or null if not covered. */
    public Pose2d poseAt(long captureNanos) { return history.at(captureNanos); }

    public double speedInPerS() { return speed; }

    public double turnRateDegPerS() { return turnRate; }

    public int acceptedCount() { return accepted; }

    public int rejectedCount() { return rejected; }

    public MeasurementGate.Decision lastDecision() { return lastDecision; }
}
