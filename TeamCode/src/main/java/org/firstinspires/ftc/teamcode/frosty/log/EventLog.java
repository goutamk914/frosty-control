package org.firstinspires.ftc.teamcode.frosty.log;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.TimeUnit;

/**
 * Non-blocking event log shared by all three projects. The loop thread calls
 * {@link #emit}, which only formats a string and offers it to a bounded queue — no file I/O
 * on the robot loop. A writer thread ({@link JsonlFileSink}) drains the queue to disk.
 * <p>
 * If the queue is ever full the record is DROPPED (never blocks) and {@link #dropped()}
 * counts it; the next successfully queued record carries {@code dropped_before} so the
 * analysis script can see the gap.
 * <p>
 * One EventLog per OpMode run. {@link #runId} ties every record of that run together.
 */
public final class EventLog {

    public static final int DEFAULT_CAPACITY = 8192;

    /** A log that discards everything (for code paths that run without logging). */
    public static EventLog disabled() {
        return new EventLog("disabled", 1, false);
    }

    public final String runId;
    private final BlockingQueue<String> queue;
    private final boolean enabled;
    private long seq = 0;
    private long dropped = 0;
    private long droppedReported = 0;

    public EventLog(String runId, int capacity) {
        this(runId, capacity, true);
    }

    private EventLog(String runId, int capacity, boolean enabled) {
        this.runId = runId;
        this.queue = new ArrayBlockingQueue<>(capacity);
        this.enabled = enabled;
    }

    /** Queue one record. Never blocks. Call from the loop thread only. */
    public void emit(LogEvent e) {
        if (!enabled) return;
        if (dropped > droppedReported) {
            e.put("dropped_before", dropped - droppedReported);
        }
        String line = e.toJson(runId, seq++);
        if (queue.offer(line)) droppedReported = dropped;
        else dropped++;
    }

    public long dropped() { return dropped; }

    public int pending() { return queue.size(); }

    /** Writer side: wait up to {@code timeoutMs} for records, then take all available. */
    List<String> drain(long timeoutMs) throws InterruptedException {
        List<String> out = new ArrayList<>();
        String first = queue.poll(timeoutMs, TimeUnit.MILLISECONDS);
        if (first == null) return out;
        out.add(first);
        queue.drainTo(out);
        return out;
    }

    /** Test/replay helper: take everything queued right now, without waiting. */
    public List<String> drainNow() {
        List<String> out = new ArrayList<>();
        queue.drainTo(out);
        return out;
    }
}
