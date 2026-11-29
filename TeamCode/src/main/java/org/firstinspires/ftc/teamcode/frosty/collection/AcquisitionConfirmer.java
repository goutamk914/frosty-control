package org.firstinspires.ftc.teamcode.frosty.collection;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;

/**
 * Decides whether a ball was physically ACQUIRED, from an intake/transfer sensor.
 * <p>
 * Reaching the target, the ball vanishing from the camera, or running the intake for a fixed
 * time are NOT acquisition. Only the sensor counts:
 * <ul>
 *   <li>the sensor must read "present" continuously for {@code debounceMs} (rejects noise), and</li>
 *   <li>must STILL read present {@code holdMs} after that (rejects a ball that touches the
 *       intake and bounces back out) -> CONFIRMED;</li>
 *   <li>present-then-absent before the hold time -> BOUNCED (a failed attempt).</li>
 * </ul>
 * FROSTY HAS NO SUCH SENSOR (team, 2026-11-28). With no sensor, {@link #update} returns
 * NO_SENSOR every time and nothing can ever be CONFIRMED; the controller then runs its
 * separate, explicitly labelled UNVERIFIED mode.
 */
public final class AcquisitionConfirmer {

    public enum Result { PENDING, CONFIRMED, BOUNCED, NO_SENSOR }

    /** Ball-present reading; return null when no sensor exists. */
    public interface Sensor {
        Boolean ballPresent();
    }

    /** The only sensor Frosty has today. */
    public static final Sensor NONE = new Sensor() {
        @Override
        public Boolean ballPresent() { return null; }
    };

    private final long debounceNanos, holdNanos;
    private final Sensor sensor;
    private long presentSince = Long.MIN_VALUE;
    private long confirmedCandidateAt = Long.MIN_VALUE;
    private Result result = Result.PENDING;

    public AcquisitionConfirmer(double debounceMs, double holdMs, Sensor sensor) {
        this.debounceNanos = (long) (debounceMs * MonoClock.NANOS_PER_MS);
        this.holdNanos = (long) (holdMs * MonoClock.NANOS_PER_MS);
        this.sensor = sensor;
    }

    public boolean hasSensor() {
        return sensor.ballPresent() != null;
    }

    /** Begin watching for one attempt. */
    public void start() {
        presentSince = Long.MIN_VALUE;
        confirmedCandidateAt = Long.MIN_VALUE;
        result = Result.PENDING;
    }

    public Result update(long now) {
        Boolean present = sensor.ballPresent();
        if (present == null) return Result.NO_SENSOR;
        if (result != Result.PENDING) return result;
        if (present) {
            if (presentSince == Long.MIN_VALUE) presentSince = now;
            if (confirmedCandidateAt == Long.MIN_VALUE && now - presentSince >= debounceNanos)
                confirmedCandidateAt = now;
            if (confirmedCandidateAt != Long.MIN_VALUE && now - confirmedCandidateAt >= holdNanos)
                result = Result.CONFIRMED;
        } else {
            if (confirmedCandidateAt != Long.MIN_VALUE) result = Result.BOUNCED;
            presentSince = Long.MIN_VALUE;
        }
        return result;
    }

    /** Threshold sensor for a future distance sensor: present when reading below thresholdIn. */
    public interface DistanceReader {
        /** Inches, or NaN when the read failed. */
        double inches();
    }

    public static Sensor distanceBelow(final DistanceReader reader, final double thresholdIn) {
        return new Sensor() {
            @Override
            public Boolean ballPresent() {
                double d = reader.inches();
                return !Double.isNaN(d) && d < thresholdIn;
            }
        };
    }
}
