package org.firstinspires.ftc.teamcode.frosty.shooting;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;

/**
 * Reads Frosty's MEASURED flywheel speed (encoder, ticks/s) and answers two questions:
 * <ol>
 *   <li>Is it at speed? Inside [READY - tolBelow, READY + tolAbove] to become ready; must
 *       leave that band by an extra {@code hyst} to stop being ready (no chatter).
 *       If READY_SPEED is not measured (NaN) it is NEVER ready.</li>
 *   <li>Did something pass through it? While the feed is open (and for a window after), a
 *       drop of more than {@code launchDip} below the pre-feed speed is logged as a
 *       "launch event". This is physical evidence that a ball went through the flywheel.
 *       It is NOT evidence that the ball scored; scoring is judged by a human observer.</li>
 * </ol>
 * The flywheel itself is still commanded exactly as qual1main does (open-loop power); this
 * class does not command anything.
 */
public final class FlywheelMonitor {

    private static final long LOG_PERIOD_NANOS = 20 * MonoClock.NANOS_PER_MS;

    private final double readySpeed, tolBelow, tolAbove, hyst, launchDip;
    private final long launchWindowNanos;
    private final EventLog log;

    private double speed = Double.NaN;
    private boolean ready = false;
    private boolean feedOpen = false;
    private long windowEnd = Long.MIN_VALUE;
    private double baseline = Double.NaN;
    private double dipMin = Double.NaN;
    private boolean dipped = false;
    private int launches = 0;
    private long lastLog = Long.MIN_VALUE;

    public FlywheelMonitor(double readySpeed, double tolBelow, double tolAbove, double hyst,
                           double launchDip, double launchWindowMs, EventLog log) {
        this.readySpeed = readySpeed;
        this.tolBelow = tolBelow;
        this.tolAbove = tolAbove;
        this.hyst = hyst;
        this.launchDip = launchDip;
        this.launchWindowNanos = (long) (launchWindowMs * MonoClock.NANOS_PER_MS);
        this.log = log;
    }

    public boolean calibrated() {
        return !Double.isNaN(readySpeed);
    }

    /** Call once per loop with the encoder velocity (ticks/s, from the bulk read). */
    public void update(long now, double ticksPerSec) {
        speed = ticksPerSec;
        if (!calibrated() || Double.isNaN(speed)) {
            ready = false;
        } else if (ready) {
            if (speed < readySpeed - tolBelow - hyst || speed > readySpeed + tolAbove + hyst) ready = false;
        } else if (speed >= readySpeed - tolBelow && speed <= readySpeed + tolAbove) {
            ready = true;
        }
        if (feedOpen) windowEnd = now + launchWindowNanos;
        if (now <= windowEnd && !Double.isNaN(baseline)) detectLaunch(now);
        if (lastLog == Long.MIN_VALUE || now - lastLog >= LOG_PERIOD_NANOS) {
            lastLog = now;
            log.emit(LogEvent.of("flywheel", now).put("v", speed).put("ready_speed", readySpeed)
                    .put("ready", ready).put("feed_open", feedOpen));
        }
    }

    /** Tell the monitor whether the stopper is commanded open this loop. */
    public void setFeedOpen(boolean open, long now) {
        if (open && !feedOpen) {
            baseline = speed;
            dipped = false;
            dipMin = Double.NaN;
            windowEnd = now + launchWindowNanos;
        }
        feedOpen = open;
    }

    private void detectLaunch(long now) {
        if (Double.isNaN(speed)) return;
        if (!dipped) {
            if (speed > baseline) baseline = speed;            // still spinning up before the ball arrives
            if (speed < baseline - launchDip) {
                dipped = true;
                dipMin = speed;
                launches++;
                log.emit(LogEvent.of("launch_detected", now).put("baseline", baseline).put("v", speed)
                        .put("dip", baseline - speed).put("n_in_window", launches)
                        .put("note", "flywheel dip: a ball passed the flywheel; not proof of scoring"));
            }
        } else {
            dipMin = Math.min(dipMin, speed);
            if (speed > baseline - launchDip / 2) dipped = false;   // recovered: next dip is another ball
        }
    }

    public boolean ready() { return ready; }

    public double speed() { return speed; }

    /** Launch events detected since construction. */
    public int launches() { return launches; }
}
