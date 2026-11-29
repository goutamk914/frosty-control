package org.firstinspires.ftc.teamcode.frosty.log;

import java.util.Locale;

/**
 * Builds one JSON-lines record. Field order is preserved. Values: numbers, booleans,
 * strings, null. Non-finite doubles are written as null (JSON has no NaN). Doubles are
 * written with up to 6 significant digits; longs exactly (timestamps are longs).
 * <p>
 * Every record gets {@code t_ns}, {@code run}, {@code seq} and {@code type} from
 * {@link EventLog#emit}; see docs/frosty/LOG_SCHEMA.md for each type's fields.
 */
public final class LogEvent {

    final String type;
    final long tNanos;
    private final StringBuilder fields = new StringBuilder(128);

    private LogEvent(String type, long tNanos) {
        this.type = type;
        this.tNanos = tNanos;
    }

    public static LogEvent of(String type, long tNanos) {
        return new LogEvent(type, tNanos);
    }

    public LogEvent put(String key, double v) {
        key(key);
        appendNumber(fields, v);
        return this;
    }

    public LogEvent put(String key, long v) {
        key(key);
        fields.append(v);
        return this;
    }

    public LogEvent put(String key, int v) {
        return put(key, (long) v);
    }

    public LogEvent put(String key, boolean v) {
        key(key);
        fields.append(v);
        return this;
    }

    public LogEvent put(String key, String v) {
        key(key);
        if (v == null) fields.append("null");
        else quote(fields, v);
        return this;
    }

    /** Raw pre-built JSON value (array/object). Caller guarantees validity. */
    public LogEvent putRaw(String key, String json) {
        key(key);
        fields.append(json == null ? "null" : json);
        return this;
    }

    private void key(String k) {
        fields.append(',');
        quote(fields, k);
        fields.append(':');
    }

    String toJson(String runId, long seq) {
        StringBuilder sb = new StringBuilder(fields.length() + 64);
        sb.append("{\"t_ns\":").append(tNanos).append(",\"run\":");
        quote(sb, runId);
        sb.append(",\"seq\":").append(seq).append(",\"type\":");
        quote(sb, type);
        sb.append(fields).append('}');
        return sb.toString();
    }

    static void appendNumber(StringBuilder sb, double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) sb.append("null");
        else if (v == Math.rint(v) && Math.abs(v) < 1e15) sb.append((long) v);
        else sb.append(String.format(Locale.US, "%.6g", v).trim());
    }

    static void quote(StringBuilder sb, String s) {
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"': sb.append("\\\""); break;
                case '\\': sb.append("\\\\"); break;
                case '\n': sb.append("\\n"); break;
                case '\r': sb.append("\\r"); break;
                case '\t': sb.append("\\t"); break;
                default:
                    if (c < 0x20) sb.append(String.format(Locale.US, "\\u%04x", (int) c));
                    else sb.append(c);
            }
        }
        sb.append('"');
    }

    /** JSON array of numbers, for putRaw. */
    public static String array(double... vs) {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < vs.length; i++) {
            if (i > 0) sb.append(',');
            appendNumber(sb, vs[i]);
        }
        return sb.append(']').toString();
    }

    /** JSON array of ints, for putRaw. */
    public static String intArray(int... vs) {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < vs.length; i++) {
            if (i > 0) sb.append(',');
            sb.append(vs[i]);
        }
        return sb.append(']').toString();
    }
}
