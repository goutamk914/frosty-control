package org.firstinspires.ftc.teamcode.frosty.hw;

import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Param;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonlFileSink;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;

import java.io.File;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Random;

/**
 * Per-OpMode-run plumbing shared by every frosty OpMode: run id, event log + background file
 * writer, actuator arbiter (ownership changes are logged), header record, loop timing.
 * <p>
 * Logs go to /sdcard/FIRST/frosty_logs/&lt;opmode&gt;_&lt;runId&gt;.jsonl on the Control Hub. Pull them
 * with {@code adb pull /sdcard/FIRST/frosty_logs logs/raw/} (docs/frosty/README.md).
 */
public final class FrostyRuntime {

    /** Bump on every deploy you test with; shown on the init screen and in every log header. */
    public static final String BUILD = "frosty-0.1.0";
    public static final String LOG_DIR = "/sdcard/FIRST/frosty_logs";

    private static final long STATS_PERIOD_NANOS = MonoClock.NANOS_PER_S;

    public final MonoClock clock = MonoClock.SYSTEM;
    public final EventLog log;
    public final ActuatorArbiter arbiter;
    public final String runId;
    private final JsonlFileSink sink;
    private final String sinkError;

    private long lastLoop = Long.MIN_VALUE, statsStart = Long.MIN_VALUE;
    private double maxLoopMs = 0, sumLoopMs = 0;
    private int loops = 0;
    private double lastAvgMs = 0, lastMaxMs = 0;

    public FrostyRuntime(String opModeName) {
        String wall = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
        runId = "R" + wall + "-" + Integer.toHexString(new Random().nextInt(0x10000) | 0x10000).substring(1);
        log = new EventLog(runId, EventLog.DEFAULT_CAPACITY);
        arbiter = new ActuatorArbiter(new ActuatorArbiter.Listener() {
            @Override
            public void onChange(ActuatorArbiter.Actuator a, String from, String to) {
                log.emit(LogEvent.of("owner", clock.nowNanos()).put("actuator", a.name())
                        .put("from", from).put("to", to));
            }
        });
        JsonlFileSink s = null;
        String err = null;
        try {
            s = new JsonlFileSink(log, new File(LOG_DIR), safe(opModeName) + "_" + runId);
            s.start();
        } catch (IOException e) {
            err = e.getMessage();
        }
        sink = s;
        sinkError = err;
        writeHeader(opModeName);
    }

    private void writeHeader(String opModeName) {
        long now = clock.nowNanos();
        StringBuilder params = new StringBuilder("[");
        boolean first = true;
        for (Param p : FrostyConfig.all()) {
            if (!first) params.append(',');
            first = false;
            params.append("{\"n\":\"").append(p.name).append("\",\"v\":")
                    .append(Double.isNaN(p.value) ? "null" : String.valueOf(p.value))
                    .append(",\"u\":\"").append(p.unit.replace("\"", "'")).append("\",\"s\":\"")
                    .append(p.status).append("\"}");
        }
        params.append(']');
        log.emit(LogEvent.of("header", now).put("opmode", opModeName).put("build", BUILD)
                .put("config", FrostyConfig.CONFIG_VERSION).put("fingerprint", FrostyConfig.fingerprint())
                .put("wall_time", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(new Date()))
                .put("clock", "System.nanoTime on Control Hub; t_ns comparable only within this run")
                .put("data", "ROBOT")
                .putRaw("params", params.toString()));
    }

    /** Call once at the top of every loop. Emits loop_stats once a second. */
    public void loopTick(long now) {
        if (lastLoop != Long.MIN_VALUE) {
            double ms = (now - lastLoop) / (double) MonoClock.NANOS_PER_MS;
            sumLoopMs += ms;
            maxLoopMs = Math.max(maxLoopMs, ms);
            loops++;
        }
        lastLoop = now;
        if (statsStart == Long.MIN_VALUE) statsStart = now;
        if (now - statsStart >= STATS_PERIOD_NANOS && loops > 0) {
            lastAvgMs = sumLoopMs / loops;
            lastMaxMs = maxLoopMs;
            log.emit(LogEvent.of("loop_stats", now).put("avg_ms", lastAvgMs).put("max_ms", lastMaxMs)
                    .put("loops", loops).put("log_dropped", log.dropped()).put("log_pending", log.pending()));
            statsStart = now;
            sumLoopMs = 0;
            maxLoopMs = 0;
            loops = 0;
        }
    }

    public String telemetryLine() {
        String file = sink == null ? "LOG FILE NOT OPEN: " + sinkError
                : sink.error() != null ? "LOG WRITE FAILED: " + sink.error().getMessage()
                : sink.file().getName();
        return String.format(Locale.US, "%s | loop %.1f ms (max %.1f) | dropped %d", file, lastAvgMs, lastMaxMs,
                log.dropped());
    }

    /** Mark something the operator observed (e.g. "robot at reference point 3"). */
    public void mark(String what, long now) {
        log.emit(LogEvent.of("operator_mark", now).put("what", what));
    }

    /** Call in the OpMode's finally block. */
    public void close(String reason) {
        log.emit(LogEvent.of("end", clock.nowNanos()).put("reason", reason));
        if (sink != null) sink.close();
    }

    private static String safe(String s) {
        return s.replaceAll("[^A-Za-z0-9_-]", "_");
    }
}
