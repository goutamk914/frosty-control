package org.firstinspires.ftc.teamcode.frosty.log;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.Charset;

/**
 * Background writer that drains an {@link EventLog} to one {@code .jsonl} file. All disk I/O
 * happens on this thread, never the robot loop. Files are never overwritten: if the name
 * exists, a numeric suffix is added, so original logs are always preserved.
 * <p>
 * Start it after the log exists; call {@link #close()} in the OpMode's stop/finally block.
 * close() waits up to 1 s for the queue to empty.
 * <p>
 * Errors are not swallowed: the first IOException is kept in {@link #error()} so the OpMode
 * can show "LOG WRITE FAILED" on telemetry.
 */
public final class JsonlFileSink implements Runnable {

    private static final long DRAIN_WAIT_MS = 100;
    private static final long CLOSE_WAIT_MS = 1000;

    private final EventLog log;
    private final File file;
    private final Thread thread;
    private volatile boolean running = true;
    private volatile IOException error;
    private volatile long linesWritten = 0;

    public JsonlFileSink(EventLog log, File directory, String baseName) throws IOException {
        this.log = log;
        if (!directory.exists() && !directory.mkdirs())
            throw new IOException("cannot create log directory " + directory);
        this.file = uniqueFile(directory, baseName);
        this.thread = new Thread(this, "frosty-log-writer");
        this.thread.setDaemon(true);
    }

    static File uniqueFile(File dir, String base) {
        File f = new File(dir, base + ".jsonl");
        int n = 1;
        while (f.exists()) f = new File(dir, base + "_" + (n++) + ".jsonl");
        return f;
    }

    public void start() {
        thread.start();
    }

    @Override
    public void run() {
        try (Writer w = new BufferedWriter(new OutputStreamWriter(
                new FileOutputStream(file, false), Charset.forName("UTF-8")))) {
            while (running || log.pending() > 0) {
                for (String line : log.drain(DRAIN_WAIT_MS)) {
                    w.write(line);
                    w.write('\n');
                    linesWritten++;
                }
                w.flush();
            }
        } catch (IOException e) {
            error = e;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Stop after writing what is queued (waits at most 1 s). */
    public void close() {
        running = false;
        try {
            thread.join(CLOSE_WAIT_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public File file() { return file; }

    public IOException error() { return error; }

    public long linesWritten() { return linesWritten; }
}
