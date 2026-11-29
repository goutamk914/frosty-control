package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * Monotonic time source for every control calculation in the frosty package.
 * <p>
 * Values are nanoseconds from an arbitrary origin. They only ever increase and are only
 * meaningful as differences on the SAME device (the Control Hub). Never compare them with
 * a Limelight timestamp, a wall-clock time ({@code System.currentTimeMillis()}), or a time
 * from another device: those clocks are not synchronized with this one.
 * <p>
 * Production code uses {@link #SYSTEM} ({@code System.nanoTime()}); tests pass a fake clock
 * so time-dependent logic is deterministic.
 */
public interface MonoClock {

    /** Current monotonic time, nanoseconds. */
    long nowNanos();

    MonoClock SYSTEM = new MonoClock() {
        @Override
        public long nowNanos() {
            return System.nanoTime();
        }
    };

    long NANOS_PER_MS = 1_000_000L;
    long NANOS_PER_S = 1_000_000_000L;
}
