package org.firstinspires.ftc.teamcode.doubleshooter.subsystems;

/**
 * Pure counting logic for the two intake sensors — no hardware, so it's unit tested
 * (see BallCounterTest). {@link Intake} feeds it distance readings every loop.
 *
 * Two sensors watch the ball path:
 *   ENTRY — at the intake mouth. A ball passing it while the intake pulls IN adds one;
 *           a ball passing it while the intake pushes OUT (eject) removes one.
 *   EXIT  — where balls leave the robot when scored/fed out. A ball that has fully
 *           passed it removes one.
 *
 * Each sensor is debounced with hysteresis: it becomes "blocked" below TRIGGER_IN and
 * only "clear" again above RELEASE_IN, so a ball wobbling at the threshold can't count
 * twice. Entry counts on the rising edge (ball arrives) so the intake can stop as early
 * as possible at capacity; exit counts on the falling edge (ball fully gone).
 */
public class BallCounter {

    public static final int MAX_BALLS = 4;

    // Distance thresholds, inches. TODO(tune): set from IntakeTest telemetry — note the
    // reading with no ball and with a ball parked in front of each sensor.
    public static final double TRIGGER_IN = 2.5;
    public static final double RELEASE_IN = 3.5;

    /** Which way balls are moving past the entry sensor. */
    public enum Direction { IN, OUT, STOPPED }

    private int count = 0;
    private boolean entryBlocked = false;
    private boolean exitBlocked = false;

    /**
     * @param entryDistance latest entry-sensor reading (inches); NaN = no new reading
     * @param exitDistance  latest exit-sensor reading (inches); NaN = no new reading
     * @param direction     what the intake motor is doing right now
     */
    public void update(double entryDistance, double exitDistance, Direction direction) {
        if (!Double.isNaN(entryDistance)) {
            boolean wasBlocked = entryBlocked;
            entryBlocked = nextBlocked(entryBlocked, entryDistance);
            if (entryBlocked && !wasBlocked) {
                if (direction == Direction.IN)
                    count = Math.min(MAX_BALLS, count + 1);
                else if (direction == Direction.OUT)
                    count = Math.max(0, count - 1);
                // STOPPED: a ball rolled up to a stationary intake — not inside, don't count.
            }
        }
        if (!Double.isNaN(exitDistance)) {
            boolean wasBlocked = exitBlocked;
            exitBlocked = nextBlocked(exitBlocked, exitDistance);
            if (wasBlocked && !exitBlocked)
                count = Math.max(0, count - 1);
        }
    }

    private static boolean nextBlocked(boolean blocked, double distance) {
        if (blocked)
            return distance <= RELEASE_IN;
        return distance < TRIGGER_IN;
    }

    public int getCount() { return count; }

    public boolean isFull() { return count >= MAX_BALLS; }

    public boolean isEmpty() { return count == 0; }

    /** Set the count directly, e.g. for preloaded balls at the start of auto. */
    public void setCount(int count) {
        this.count = Math.max(0, Math.min(MAX_BALLS, count));
    }

    public boolean isEntryBlocked() { return entryBlocked; }

    public boolean isExitBlocked() { return exitBlocked; }
}
