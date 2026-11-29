package org.firstinspires.ftc.teamcode.frosty;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;

/** Deterministic clock for tests. SYNTHETIC time only. */
public final class FakeClock implements MonoClock {

    private long now;

    public FakeClock(long startNanos) {
        now = startNanos;
    }

    @Override
    public long nowNanos() {
        return now;
    }

    public void advanceMs(double ms) {
        now += (long) (ms * NANOS_PER_MS);
    }

    public static long ms(double ms) {
        return (long) (ms * NANOS_PER_MS);
    }
}
