package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonlFileSink;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.Charset;
import java.nio.file.Files;
import java.util.List;

/** JSON-lines formatting, non-blocking drop behaviour, file sink. SYNTHETIC records only. */
public class EventLogTest {

    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    @Test
    public void formatsRecordWithEnvelopeAndEscapes() {
        EventLog log = new EventLog("R1", 16);
        log.emit(LogEvent.of("shoot_state", 123L).put("from", "ALIGN").put("to", "READY")
                .put("reason", "say \"hi\"\n").put("err", 1.25).put("n", 3).put("nan", Double.NaN));
        String line = log.drainNow().get(0);
        assertEquals("{\"t_ns\":123,\"run\":\"R1\",\"seq\":0,\"type\":\"shoot_state\",\"from\":\"ALIGN\","
                + "\"to\":\"READY\",\"reason\":\"say \\\"hi\\\"\\n\",\"err\":1.25000,\"n\":3,\"nan\":null}", line);
    }

    @Test
    public void neverBlocksAndReportsDrops() {
        EventLog log = new EventLog("R1", 2);
        for (int i = 0; i < 5; i++) log.emit(LogEvent.of("x", i));
        assertEquals(3, log.dropped());
        List<String> first = log.drainNow();
        assertEquals(2, first.size());
        log.emit(LogEvent.of("y", 10));
        String next = log.drainNow().get(0);
        assertTrue(next, next.contains("\"dropped_before\":3"));
    }

    @Test
    public void sinkWritesEveryQueuedLineAndNeverOverwrites() throws Exception {
        File dir = tmp.newFolder("logs");
        EventLog log = new EventLog("R2", 64);
        JsonlFileSink sink = new JsonlFileSink(log, dir, "run");
        sink.start();
        for (int i = 0; i < 20; i++) log.emit(LogEvent.of("tick", i).put("i", i));
        sink.close();
        assertNull(sink.error());
        List<String> lines = Files.readAllLines(sink.file().toPath(), Charset.forName("UTF-8"));
        assertEquals(20, lines.size());
        assertTrue(lines.get(19).contains("\"i\":19"));

        JsonlFileSink second = new JsonlFileSink(new EventLog("R3", 4), dir, "run");
        assertEquals("run_1.jsonl", second.file().getName());
    }

    @Test
    public void arraysUseJsonNullForNaN() {
        assertEquals("[1,null,2.50000]", LogEvent.array(1, Double.NaN, 2.5));
        assertEquals("[30,31]", LogEvent.intArray(30, 31));
    }
}
