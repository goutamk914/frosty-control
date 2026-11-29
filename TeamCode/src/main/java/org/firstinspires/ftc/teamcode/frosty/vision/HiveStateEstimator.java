package org.firstinspires.ftc.teamcode.frosty.vision;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation.State;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame.TagSighting;

import java.util.Locale;

/**
 * Turns the tag pipeline's frames into a {@link HiveObservation} for one HIVE, using
 * TEMPORAL CONSISTENCY, not single frames.
 *
 * <h3>Evidence used (all from the camera + odometry yaw rate)</h3>
 * <ol>
 *   <li>Which of the HIVE's two tag clusters is visible (manual 9.9: tags on the CELL
 *       bottoms). A change of visible cluster between frames = the HIVE tipped. This relies
 *       on the HYPOTHESIS in {@link HiveTagLayout} and must be validated on real images.</li>
 *   <li>The cluster's vertical angle (ty). The robot drives on a flat floor, so its own
 *       motion changes ty only slowly (translation); a HIVE swinging changes it quickly.
 *       Jumps/rates above calibrated limits = motion. While the robot turns faster than the
 *       limit, the test is not trusted and the state is UNKNOWN.</li>
 *   <li>Time since the last detection: short gaps -> UNKNOWN (occlusion is common and is not
 *       a tip); long gaps -> LOST.</li>
 * </ol>
 * <h3>Where it remains ambiguous</h3>
 * A tip that happens entirely during an occlusion is only noticed when the cluster
 * reappears (cluster change). A slow HIVE motion below the rate limit is not seen. A HIVE
 * that is bumped but does not tip may read as MOVING briefly — that is a safe failure
 * (feeding pauses). See docs/frosty/PROJECT1.md.
 */
public final class HiveStateEstimator {

    /** Thresholds (FrostyConfig.Hive + Vision + Aim). */
    public static final class Thresholds {
        public final int stableFrames;
        public final double stableMs, motionRateDegPerS, tyJumpDeg, robotTurnLimitDegPerS;
        public final double unknownAfterMs, lostAfterMs, movingHoldMs, maxFrameAgeMs, txOffsetDeg;

        public Thresholds(int stableFrames, double stableMs, double motionRateDegPerS, double tyJumpDeg,
                          double robotTurnLimitDegPerS, double unknownAfterMs, double lostAfterMs,
                          double movingHoldMs, double maxFrameAgeMs, double txOffsetDeg) {
            this.stableFrames = stableFrames;
            this.stableMs = stableMs;
            this.motionRateDegPerS = motionRateDegPerS;
            this.tyJumpDeg = tyJumpDeg;
            this.robotTurnLimitDegPerS = robotTurnLimitDegPerS;
            this.unknownAfterMs = unknownAfterMs;
            this.lostAfterMs = lostAfterMs;
            this.movingHoldMs = movingHoldMs;
            this.maxFrameAgeMs = maxFrameAgeMs;
            this.txOffsetDeg = txOffsetDeg;
        }
    }

    /** Frames further apart than this are not used for a rate estimate. */
    private static final double MAX_RATE_GAP_MS = 150;

    private final Alliance hive;
    private final Thresholds th;
    private final EventLog log;

    private VisionFrame lastFrame;
    private long lastDetect = Long.MIN_VALUE;   // capture time of last frame with our tags
    private CellSide lastSide;
    private double lastTx = Double.NaN, lastTy = Double.NaN;
    private int lastTagCount = 0;
    private long lastMotion = Long.MIN_VALUE;
    private boolean ambiguous = false;
    private boolean turningTooFast = false;
    private int consistentFrames = 0;
    private long consistentSince = Long.MIN_VALUE;
    private String lastEvidence = "never seen";
    private State lastState = null;

    public HiveStateEstimator(Alliance hive, Thresholds th, EventLog log) {
        this.hive = hive;
        this.th = th;
        this.log = log;
    }

    /**
     * @param frame             this loop's frame AFTER PipelineScheduler filtering (null/invalid = no data)
     * @param robotTurnDegPerS  odometry yaw rate now
     */
    public HiveObservation update(VisionFrame frame, double robotTurnDegPerS, long now) {
        if (frame != null && frame.valid && !frame.sameResultAs(lastFrame)) {
            lastFrame = frame;
            ingest(frame, robotTurnDegPerS);
        }
        return observe(now);
    }

    private void ingest(VisionFrame f, double turnDps) {
        int audience = 0, far = 0;
        double txA = 0, tyA = 0, txF = 0, tyF = 0;
        for (TagSighting t : f.tags) {
            if (HiveTagLayout.allianceOf(t.id) != hive) continue;
            if (HiveTagLayout.sideOf(t.id) == CellSide.AUDIENCE) { audience++; txA += t.txDeg; tyA += t.tyDeg; }
            else { far++; txF += t.txDeg; tyF += t.tyDeg; }
        }
        if (audience + far == 0) {
            logFrame(f, null, 0, Double.NaN, Double.NaN, "no tags of this HIVE");
            return;
        }
        long cap = f.captureNanos;
        boolean gap = lastDetect == Long.MIN_VALUE || ms(cap - lastDetect) > th.unknownAfterMs;
        if (audience > 0 && far > 0) {
            ambiguous = true;
            resetConsistency(cap);
            lastSide = null;
            lastDetect = cap;
            lastEvidence = "both clusters visible (" + audience + " audience, " + far + " far)";
            logFrame(f, null, audience + far, Double.NaN, Double.NaN, lastEvidence);
            return;
        }
        ambiguous = false;
        CellSide side = audience > 0 ? CellSide.AUDIENCE : CellSide.FAR;
        int n = audience > 0 ? audience : far;
        double tx = (audience > 0 ? txA : txF) / n;
        double ty = (audience > 0 ? tyA : tyF) / n;

        String evidence;
        turningTooFast = Math.abs(turnDps) > th.robotTurnLimitDegPerS;
        double dtMs = lastDetect == Long.MIN_VALUE ? Double.NaN : ms(cap - lastDetect);
        if (turningTooFast) {
            resetConsistency(cap);
            evidence = String.format(Locale.US, "robot turning %.0f deg/s > %.0f: motion test not trusted",
                    turnDps, th.robotTurnLimitDegPerS);
        } else if (lastSide != null && side != lastSide && !(dtMs > th.lostAfterMs)) {
            lastMotion = cap;
            resetConsistency(cap);
            evidence = "visible cluster changed " + lastSide + "->" + side + " (tip)";
        } else if (lastSide == side && dtMs > 0 && dtMs <= MAX_RATE_GAP_MS
                && (Math.abs(ty - lastTy) > th.tyJumpDeg || Math.abs(ty - lastTy) / dtMs * 1000 > th.motionRateDegPerS)) {
            lastMotion = cap;
            resetConsistency(cap);
            evidence = String.format(Locale.US, "ty moved %.1f deg in %.0f ms", ty - lastTy, dtMs);
        } else {
            if (gap) resetConsistency(cap);
            if (consistentFrames == 0) consistentSince = cap;
            consistentFrames++;
            evidence = gap ? "re-acquired after gap" : "consistent";
        }
        lastSide = side;
        lastTx = tx;
        lastTy = ty;
        lastTagCount = n;
        lastDetect = cap;
        lastEvidence = evidence;
        logFrame(f, side, n, tx, ty, evidence);
    }

    private void resetConsistency(long cap) {
        consistentFrames = 0;
        consistentSince = cap;
    }

    private HiveObservation observe(long now) {
        State s;
        String why;
        double since = lastDetect == Long.MIN_VALUE ? Double.POSITIVE_INFINITY : ms(now - lastDetect);
        double consistentMs = consistentFrames == 0 || consistentSince == Long.MIN_VALUE ? 0 : ms(lastDetect - consistentSince);
        if (since > th.lostAfterMs) {
            s = State.LOST;
            why = lastDetect == Long.MIN_VALUE ? "never seen" : String.format(Locale.US, "no detection for %.0f ms", since);
        } else if (lastMotion != Long.MIN_VALUE && ms(now - lastMotion) <= th.movingHoldMs) {
            s = State.MOVING;
            why = lastEvidence;
        } else if (since > th.unknownAfterMs) {
            s = State.UNKNOWN;
            why = String.format(Locale.US, "no detection for %.0f ms (not assumed to be a tip)", since);
        } else if (ambiguous || turningTooFast) {
            s = State.UNKNOWN;
            why = lastEvidence;
        } else if (consistentFrames >= th.stableFrames && consistentMs >= th.stableMs) {
            s = State.READY;
            why = String.format(Locale.US, "%d consistent frames over %.0f ms", consistentFrames, consistentMs);
        } else {
            s = State.UNKNOWN;
            why = String.format(Locale.US, "settling: %d/%d frames, %.0f/%.0f ms",
                    consistentFrames, th.stableFrames, consistentMs, th.stableMs);
        }
        boolean valid = lastSide != null && !ambiguous && since <= th.maxFrameAgeMs;
        double aim = valid ? -(lastTx - th.txOffsetDeg) : Double.NaN;
        if (s != lastState) {
            log.emit(LogEvent.of("hive_state", now).put("hive", hive.name()).put("from", String.valueOf(lastState))
                    .put("to", s.name()).put("why", why).put("frames", consistentFrames).put("consistent_ms", consistentMs));
            lastState = s;
        }
        return new HiveObservation(now, lastDetect, valid, aim, lastTy, lastTagCount,
                lastDetect == Long.MIN_VALUE ? Double.POSITIVE_INFINITY : since, s, lastSide,
                consistentFrames, consistentMs, why);
    }

    private void logFrame(VisionFrame f, CellSide side, int n, double tx, double ty, String evidence) {
        log.emit(LogEvent.of("hive_frame", f.readNanos).put("hive", hive.name()).put("capture_ns", f.captureNanos)
                .put("stamp", f.sourceStamp).put("side", side == null ? null : side.name()).put("tags", n)
                .put("tx", tx).put("ty", ty).put("evidence", evidence));
    }

    private static double ms(long nanos) {
        return nanos / (double) MonoClock.NANOS_PER_MS;
    }
}
