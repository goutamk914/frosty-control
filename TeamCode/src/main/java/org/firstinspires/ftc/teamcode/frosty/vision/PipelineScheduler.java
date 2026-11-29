package org.firstinspires.ftc.teamcode.frosty.vision;

/**
 * Owns the ONE Limelight's pipeline selection. Frosty's projects need two pipelines (tags for
 * HIVE observation + localization, the neural detector for balls), and the camera runs one
 * at a time. Without a single owner, collection could switch to balls while the shooting
 * assist is still reading "tag" results — or read frames left over from the old pipeline.
 *
 * <h3>Rules</h3>
 * <ol>
 *   <li>Only the current {@link #owner()} may switch pipelines ({@link #request}).</li>
 *   <li>Every switch increments {@link #generation()} and records the switch time.</li>
 *   <li>{@link #usable} rejects a frame unless it is from the active pipeline, was CAPTURED
 *       after the switch, and arrived at least {@code settleNanos} after it.</li>
 * </ol>
 * So after a switch, both consumers see "no data" (with a reason) until fresh frames from
 * the new pipeline arrive — never a stale or wrongly interpreted frame.
 */
public final class PipelineScheduler {

    public static final String NO_OWNER = "none";

    private final long settleNanos;
    private int active;
    private long generation = 0;
    private long switchedAt;
    private String owner = NO_OWNER;

    /** @param initialPipeline pipeline the camera is started on; switch time = startNanos. */
    public PipelineScheduler(int initialPipeline, long startNanos, long settleNanos) {
        this.active = initialPipeline;
        this.switchedAt = startNanos;
        this.settleNanos = settleNanos;
    }

    /** Become the owner (only if free or already owner). */
    public boolean claim(String who) {
        if (!NO_OWNER.equals(owner) && !owner.equals(who)) return false;
        owner = who;
        return true;
    }

    public void release(String who) {
        if (owner.equals(who)) owner = NO_OWNER;
    }

    public String owner() { return owner; }

    /**
     * Ask for a pipeline. Returns true when the request was accepted (now active, or switch
     * started). The caller must then actually command the camera if {@link #needsCommand()}.
     */
    public boolean request(String who, int pipeline, long nowNanos) {
        if (!owner.equals(who)) return false;
        if (pipeline != active) {
            active = pipeline;
            generation++;
            switchedAt = nowNanos;
            pendingCommand = true;
        }
        return true;
    }

    private boolean pendingCommand = false;

    /** True once after a switch: the hardware adapter must send pipelineSwitch(active()). */
    public boolean needsCommand() {
        boolean p = pendingCommand;
        pendingCommand = false;
        return p;
    }

    /** The camera refused the switch: send it again next loop. */
    public void commandFailed() {
        pendingCommand = true;
    }

    public int active() { return active; }

    public long generation() { return generation; }

    public long switchedAt() { return switchedAt; }

    /** Null if usable, otherwise the reason it must be ignored. */
    public String rejectReason(VisionFrame f) {
        if (f == null) return "null";
        if (!f.valid) return f.invalidReason;
        if (f.pipeline != active) return "wrong_pipeline";
        if (f.captureNanos < switchedAt) return "captured_before_switch";
        if (f.receiptNanos < switchedAt + settleNanos) return "pipeline_settling";
        return null;
    }

    public boolean usable(VisionFrame f) {
        return rejectReason(f) == null;
    }
}
