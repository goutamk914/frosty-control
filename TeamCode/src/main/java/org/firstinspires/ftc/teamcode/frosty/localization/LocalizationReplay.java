package org.firstinspires.ftc.teamcode.frosty.localization;

import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.core.PoseHistory;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.JsonLine;

import java.util.List;
import java.util.Map;

/**
 * Re-runs Project 3's gate + corrector over a RECORDED log, with any mode/gains/limits.
 * This is how the same real observations are compared between odometry-only and corrected
 * estimators, and how gains are chosen without driving the robot again.
 * <p>
 * Input: the original run's {@code loc_odom} and {@code loc_meas} records. Raw odometry is
 * recovered as {@code pose - off} (the run's cumulative applied correction), so a log from
 * any mode can be replayed. The replay keeps its OWN cumulative correction and adds it to
 * raw odometry, exactly as the Pinpoint would have been shifted on the robot.
 * <p>
 * Output: a new log whose run id starts with {@code REPLAY-of-}, so replayed decisions are
 * never mixed up with what the robot did. Measurements are camera solutions, which do not
 * depend on odometry, so replaying them is valid. What is NOT replayed: how a correction
 * would have changed the robot's driving (paths, aim) — replay evaluates the estimate only.
 */
public final class LocalizationReplay {

    private LocalizationReplay() {}

    public static List<String> run(List<String> lines, LocalizationManager.Mode mode,
                                   LocalizationManager.Gains gains, MeasurementGate.Limits limits,
                                   int historySamples) {
        String originalRun = "unknown";
        EventLog[] holder = new EventLog[1];
        LocalizationManager mgr = null;
        final double[] off = new double[3];   // replay's own cumulative correction

        for (String line : lines) {
            if (line.trim().isEmpty()) continue;
            Map<String, Object> e = JsonLine.parse(line);
            String type = JsonLine.str(e, "type");
            if (mgr == null) {
                originalRun = String.valueOf(JsonLine.str(e, "run"));
                holder[0] = new EventLog("REPLAY-of-" + originalRun, 1 << 20);
                mgr = new LocalizationManager(mode,
                        new PoseHistory(historySamples, 25 * 1_000_000L),
                        new MeasurementGate(limits), gains,
                        new LocalizationManager.PoseIO() {
                            @Override
                            public void setPose(Pose2d pose) { /* replay: offset tracked by listener */ }
                        }, holder[0]);
                mgr.addListener(new LocalizationManager.CorrectionListener() {
                    @Override
                    public void onCorrection(long t, double dx, double dy, double dh) {
                        off[0] += dx;
                        off[1] += dy;
                        off[2] += dh;
                    }
                });
            }
            long t = JsonLine.lng(e, "t_ns");
            if ("loc_odom".equals(type)) {
                double rawX = JsonLine.num(e, "x") - zeroIfNaN(JsonLine.num(e, "off_x"));
                double rawY = JsonLine.num(e, "y") - zeroIfNaN(JsonLine.num(e, "off_y"));
                double rawH = Math.toRadians(JsonLine.num(e, "h_deg") - zeroIfNaN(JsonLine.num(e, "off_h_deg")));
                mgr.recordOdometry(t, new Pose2d(rawX + off[0], rawY + off[1], rawH + off[2]));
            } else if ("loc_meas".equals(type) && JsonLine.bool(e, "ok")) {
                mgr.onMeasurement(toMeasurement(e), t);
            }
        }
        return holder[0] == null ? java.util.Collections.<String>emptyList() : holder[0].drainNow();
    }

    @SuppressWarnings("unchecked")
    static VisionPoseMeasurement toMeasurement(Map<String, Object> e) {
        List<Object> tags = (List<Object>) e.get("tags");
        int[] ids = new int[tags == null ? 0 : tags.size()];
        for (int k = 0; k < ids.length; k++) ids[k] = ((Double) tags.get(k)).intValue();
        return new VisionPoseMeasurement(JsonLine.lng(e, "capture_ns"), JsonLine.lng(e, "receipt_ns"),
                JsonLine.num(e, "stamp"),
                new Pose2d(JsonLine.num(e, "x"), JsonLine.num(e, "y"), Math.toRadians(JsonLine.num(e, "h_deg"))),
                ids, JsonLine.num(e, "dist_in"), JsonLine.num(e, "spread_in"), JsonLine.num(e, "z_in"),
                JsonLine.bool(e, "heading_observable"));
    }

    private static double zeroIfNaN(double v) {
        return Double.isNaN(v) ? 0 : v;
    }
}
