package org.firstinspires.ftc.teamcode.frosty.collection;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;

/**
 * Persistent ball tracks in the FIELD frame, so the selector reasons about "ball #3" rather
 * than about whichever box is biggest this frame.
 * <ul>
 *   <li>Each detection is projected with {@link BallProjector} and placed on the field using
 *       the robot pose AT CAPTURE TIME (from PoseHistory), not the latest pose.</li>
 *   <li>Association: nearest unmatched track within {@code gateIn}; otherwise a new track.</li>
 *   <li>The same camera result seen twice is ignored, so repeated frames never create
 *       duplicates or inflate hit counts.</li>
 *   <li>Tracks unseen for {@code expireMs} are removed. Tracks that failed too often are
 *       marked abandoned and never selected again.</li>
 * </ul>
 * Track "quality" indicators are explicit: hits, age, mean detector score (the detector's own
 * number, not a probability) and positional spread. No combined probability is claimed.
 */
public final class BallTracker {

    /** One tracked ball. Mutable only through the tracker. */
    public static final class Track {
        public final int id;
        private double x, y;
        private String className;
        private int hits;
        private final long firstSeen;
        private long lastSeen;
        private double scoreSum;
        private double sqResidualSum;
        private int fails;
        private boolean abandoned;

        Track(int id, double x, double y, String cls, double score, long t) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.className = cls;
            this.hits = 1;
            this.firstSeen = t;
            this.lastSeen = t;
            this.scoreSum = score;
        }

        public double x() { return x; }
        public double y() { return y; }
        public String className() { return className; }
        public int hits() { return hits; }
        public long firstSeen() { return firstSeen; }
        public long lastSeen() { return lastSeen; }
        public double meanDetectorScore() { return scoreSum / hits; }
        /** RMS distance of observations from the track mean, inches. */
        public double spreadIn() { return hits < 2 ? 0 : Math.sqrt(sqResidualSum / (hits - 1)); }
        public int fails() { return fails; }
        public boolean abandoned() { return abandoned; }
        public double ageMs(long now) { return (now - lastSeen) / (double) MonoClock.NANOS_PER_MS; }
    }

    /** Radius (inches) to project a detection of this class with; NaN = unknown class (dropped). */
    public interface RadiusForClass {
        double radiusIn(String className);
    }

    private final double gateIn;
    private final int confirmHits;
    private final double expireMs;
    private final int maxFails;
    private final EventLog log;
    private final List<Track> tracks = new ArrayList<>();
    private int nextId = 1;
    private VisionFrame lastFrame;

    public BallTracker(double gateIn, int confirmHits, double expireMs, int maxFails, EventLog log) {
        this.gateIn = gateIn;
        this.confirmHits = confirmHits;
        this.expireMs = expireMs;
        this.maxFails = maxFails;
        this.log = log;
    }

    /**
     * Add one ball-pipeline frame. {@code poseAtCapture} must come from PoseHistory at
     * frame.captureNanos; null means "not covered" and the frame is skipped (logged).
     */
    public void ingest(VisionFrame f, Pose2d poseAtCapture, BallProjector proj, RadiusForClass radii, long now) {
        if (f == null || !f.valid || f.sameResultAs(lastFrame)) return;
        lastFrame = f;
        if (poseAtCapture == null) {
            log.emit(LogEvent.of("ball_frame_skipped", now).put("reason", "no_pose_at_capture")
                    .put("capture_ns", f.captureNanos));
            return;
        }
        java.util.Set<Integer> matched = new java.util.HashSet<>();   // track ids used this frame
        for (VisionFrame.BallSighting b : f.balls) {
            double r = radii.radiusIn(b.className);
            BallProjector.Result p = Double.isNaN(r) ? null : proj.project(b.txDeg, b.tyDeg, r);
            LogEvent det = LogEvent.of("ball_det", now).put("capture_ns", f.captureNanos).put("stamp", f.sourceStamp)
                    .put("tx", b.txDeg).put("ty", b.tyDeg).put("area", b.area).put("cls", b.className)
                    .put("score", b.detectorScore)
                    .put("pose_x", poseAtCapture.x).put("pose_y", poseAtCapture.y)
                    .put("pose_h_deg", Math.toDegrees(poseAtCapture.heading));
            if (p == null || !p.ok) {
                log.emit(det.put("ok", false).put("reason", p == null ? "unknown_class" : p.reason));
                continue;
            }
            Pose2d field = poseAtCapture.transform(new Pose2d(p.xRobot, p.yRobot, 0));
            int best = -1;
            double bestD = gateIn;
            for (int k = 0; k < tracks.size(); k++) {
                if (matched.contains(tracks.get(k).id)) continue;
                double d = Math.hypot(tracks.get(k).x - field.x, tracks.get(k).y - field.y);
                if (d <= bestD) { bestD = d; best = k; }
            }
            Track t;
            if (best >= 0) {
                t = tracks.get(best);
                t.hits++;
                double dx = field.x - t.x, dy = field.y - t.y;
                t.sqResidualSum += dx * dx + dy * dy;
                double w = 1.0 / Math.min(t.hits, 10);   // running mean, then slow EMA
                t.x += dx * w;
                t.y += dy * w;
                t.lastSeen = f.captureNanos;
                t.scoreSum += b.detectorScore;
                t.className = b.className;
            } else {
                t = new Track(nextId++, field.x, field.y, b.className, b.detectorScore, f.captureNanos);
                tracks.add(t);
                log.emit(LogEvent.of("track", now).put("event", "new").put("id", t.id).put("x", t.x).put("y", t.y)
                        .put("cls", t.className));
            }
            matched.add(t.id);
            log.emit(det.put("ok", true).put("rx", p.xRobot).put("ry", p.yRobot).put("range", p.rangeIn)
                    .put("fx", field.x).put("fy", field.y).put("track", t.id));
        }
    }

    /** Remove tracks unseen for longer than the expiry. Call once per loop. */
    public void expire(long now) {
        Iterator<Track> it = tracks.iterator();
        while (it.hasNext()) {
            Track t = it.next();
            if (t.ageMs(now) > expireMs) {
                it.remove();
                log.emit(LogEvent.of("track", now).put("event", "expired").put("id", t.id).put("hits", t.hits));
            }
        }
    }

    /**
     * Move every track by an applied localization correction (field inches), so tracks stay in
     * the same frame as the corrected pose. Heading corrections are not applied to tracks
     * (heading correction is disabled; see PROJECT3).
     */
    public void shiftAll(double dx, double dy) {
        for (Track t : tracks) {
            t.x += dx;
            t.y += dy;
        }
    }

    /** Record a failed pickup attempt; abandon after too many. */
    public void markFailed(int id, long now) {
        Track t = get(id);
        if (t == null) return;
        t.fails++;
        if (t.fails > maxFails) t.abandoned = true;
        log.emit(LogEvent.of("track", now).put("event", t.abandoned ? "abandoned" : "failed").put("id", id)
                .put("fails", t.fails));
    }

    /** Remove a track (collected, or attempted in unverified mode). */
    public void remove(int id, String why, long now) {
        Iterator<Track> it = tracks.iterator();
        while (it.hasNext()) {
            if (it.next().id == id) {
                it.remove();
                log.emit(LogEvent.of("track", now).put("event", "removed").put("id", id).put("why", why));
                return;
            }
        }
    }

    public Track get(int id) {
        for (Track t : tracks) if (t.id == id) return t;
        return null;
    }

    public boolean confirmed(Track t) {
        return t.hits >= confirmHits;
    }

    public List<Track> tracks() {
        return Collections.unmodifiableList(tracks);
    }
}
