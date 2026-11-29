package org.firstinspires.ftc.teamcode.frosty.hw;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

import java.util.ArrayList;
import java.util.List;

/**
 * The only class that touches the Limelight 3A SDK. Produces one {@link VisionFrame} per
 * loop and is the only place pipeline switches are sent (as decided by the
 * {@link PipelineScheduler}).
 * <p>
 * FROSTY HAS NO LIMELIGHT MOUNTED (2026-11-28). {@link #tryCreate} returns null when
 * "limelight" is not in the active configuration, and every consumer treats that as "no
 * camera": HIVE state unobserved, no localization measurements, no ball detections.
 * <p>
 * Results are polled by the SDK on its own thread; {@code getLatestResult()} only returns the
 * newest parsed result, so this call does not block the loop on the camera.
 */
public final class LimelightSource {

    public static final String NAME = "limelight";

    private final Limelight3A ll;
    private final PipelineScheduler sched;
    private final EventLog log;
    private final double transportMs = FrostyConfig.Camera.TRANSPORT_LATENCY.value;
    private final double minBallScore = FrostyConfig.Vision.MIN_BALL_CONFIDENCE.value;
    private double lastStamp = Double.NaN;
    private int lastPipeline = -1;

    private LimelightSource(Limelight3A ll, PipelineScheduler sched, EventLog log) {
        this.ll = ll;
        this.sched = sched;
        this.log = log;
        ll.setPollRateHz((int) FrostyConfig.Vision.POLL_RATE.value);
        ll.pipelineSwitch(sched.active());
        ll.start();
    }

    /** Null when no Limelight is configured on this robot. */
    public static LimelightSource tryCreate(HardwareMap hm, PipelineScheduler sched, EventLog log) {
        Limelight3A ll = hm.tryGet(Limelight3A.class, NAME);
        if (ll == null) {
            log.emit(LogEvent.of("blocker", System.nanoTime()).put("what", "no_limelight")
                    .put("detail", "'limelight' not in robot configuration: vision features unavailable"));
            return null;
        }
        return new LimelightSource(ll, sched, log);
    }

    /** Read this loop's frame. Returns VisionFrame.none(reason) whenever the data is unusable. */
    public VisionFrame read(long now) {
        if (sched.needsCommand()) {
            boolean ok = ll.pipelineSwitch(sched.active());
            log.emit(LogEvent.of("pipeline_switch", now).put("to", sched.active()).put("gen", sched.generation())
                    .put("owner", sched.owner()).put("sent", ok));
            if (!ok) sched.commandFailed();   // retried next loop
        }
        LLResult r = ll.getLatestResult();
        if (r == null) return VisionFrame.none("no_result", now, sched.generation());
        if (!r.isValid()) return VisionFrame.none("invalid_result", now, sched.generation());
        // The SDK returns the same latest result every loop until a new one arrives: report a
        // repeat as "duplicate" once here, so no consumer reprocesses or re-logs it.
        if (r.getPipelineIndex() == lastPipeline && Double.compare(r.getTimestamp(), lastStamp) == 0)
            return VisionFrame.none("duplicate", now, sched.generation());
        lastPipeline = r.getPipelineIndex();
        lastStamp = r.getTimestamp();
        List<VisionFrame.TagSighting> tags = new ArrayList<>();
        List<LLResultTypes.FiducialResult> fids = r.getFiducialResults();
        if (fids != null) {
            for (LLResultTypes.FiducialResult f : fids) {
                tags.add(new VisionFrame.TagSighting(f.getFiducialId(), f.getTargetXDegrees(),
                        f.getTargetYDegrees(), f.getTargetArea(), lensPosInTag(f.getCameraPoseTargetSpace())));
            }
        }
        List<VisionFrame.BallSighting> balls = new ArrayList<>();
        List<LLResultTypes.DetectorResult> dets = r.getDetectorResults();
        if (dets != null) {
            for (LLResultTypes.DetectorResult d : dets) {
                if (d.getConfidence() < minBallScore) continue;
                balls.add(new VisionFrame.BallSighting(d.getTargetXDegrees(), d.getTargetYDegrees(),
                        d.getTargetArea(), d.getClassName(), d.getConfidence()));
            }
        }
        VisionFrame f = new VisionFrame(r.getPipelineIndex(), sched.generation(), r.getTimestamp(), now,
                r.getStaleness(), r.getCaptureLatency(), r.getTargetingLatency(), transportMs, tags, balls);
        String reject = sched.rejectReason(f);
        if (reject != null) return VisionFrame.none(reject, now, sched.generation());
        return f;
    }

    /**
     * Limelight "camera pose in target space" -> lens POSITION in the frosty tag frame
     * (inches; +X right, +Y up, +Z out of the printed face toward the viewer). Rotation is
     * deliberately NOT used (see TagPoseSolver: position-only).
     * <p>
     * ASSUMPTION, UNVERIFIED: Limelight target-space Y points DOWN and the SDK's Pose3D carries
     * meters unchanged, so y is negated. As documented, (+X right, +Y down, +Z out) would be
     * left-handed, which is exactly why this must be checked on the real camera (PROJECT3
     * "tag convention" test: move the camera right/up/back from a tag and watch x/y/z) before
     * FrostyConfig.Loc.TAG_CONVENTION_VERIFIED is set.
     */
    static double[] lensPosInTag(Pose3D p) {
        if (p == null || p.getPosition() == null) return null;
        Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
        return new double[]{pos.x, -pos.y, pos.z};
    }

    /** Save a Limelight snapshot on the camera (for annotated evidence images). */
    public boolean snapshot(String name) {
        return ll.captureSnapshot(name);
    }

    public boolean connected() {
        return ll.isConnected();
    }

    public void stop() {
        ll.stop();
    }
}
