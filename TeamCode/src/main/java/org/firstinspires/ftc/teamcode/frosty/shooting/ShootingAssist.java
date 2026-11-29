package org.firstinspires.ftc.teamcode.frosty.shooting;

import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;

import java.util.EnumSet;

/**
 * Project 1 state machine: coordinates target observation, robot rotation, flywheel readiness
 * and feeding. Pure logic — it outputs commands; FrostyHardware applies them only while this
 * component owns the actuators.
 * <pre>
 *  MANUAL --request--> ACQUIRE --target--> ALIGN --conditions met--> READY --dwell--> FEED
 *    ^                    |                  |                         |               |
 *    |                 timeout            timeout                 condition lost   condition lost
 *    |                    v                  v                         v               v
 *    +--release/override-- FAULT <---------- + <---timeout--- RECOVER <---------------+
 * </pre>
 * (docs/frosty/PROJECT1.md has the full diagram generated from this code's transitions.)
 *
 * <h3>Driver axes in TeleOp</h3>
 * While engaged the assist commands ROTATION only; the driver keeps forward/strafe. Releasing
 * the button, or moving the turn stick past the override threshold, returns rotation (and the
 * stopper) to the driver in the same loop.
 *
 * <h3>Frosty's feeder, and what happens if readiness is lost mid-feed</h3>
 * Frosty feeds by opening the stopper servo while the intake pushes balls up into the
 * flywheel. The stopper can close at any time, but a ball already past the stopper cannot
 * be pulled back: it WILL be launched. So on any readiness loss during FEED the assist closes
 * the stopper immediately, stops the intake feed, and logs {@code committed_launch_possible}
 * if the stopper had been open longer than its travel time. Nothing else is attempted.
 *
 * <h3>What is and is not confirmed</h3>
 * A feed command is not a launch. The only physical launch evidence is the flywheel speed
 * dip ({@link FlywheelMonitor}). Whether the ball SCORED is recorded by a human observer.
 */
public final class ShootingAssist {

    public enum State { MANUAL, ACQUIRE, ALIGN, READY, FEED, RECOVER, FAULT }

    /** One loop's inputs. */
    public static final class Inputs {
        public final boolean requested;
        public final double driverTurnStick;
        public final boolean targetValid;
        public final double aimErrorDeg;
        public final boolean hiveObserved;
        public final HiveObservation.State hiveState;
        public final boolean flywheelCalibrated;
        public final boolean flywheelReady;

        public Inputs(boolean requested, double driverTurnStick, boolean targetValid, double aimErrorDeg,
                      boolean hiveObserved, HiveObservation.State hiveState, boolean flywheelCalibrated,
                      boolean flywheelReady) {
            this.requested = requested;
            this.driverTurnStick = driverTurnStick;
            this.targetValid = targetValid;
            this.aimErrorDeg = aimErrorDeg;
            this.hiveObserved = hiveObserved;
            this.hiveState = hiveState;
            this.flywheelCalibrated = flywheelCalibrated;
            this.flywheelReady = flywheelReady;
        }
    }

    /** Commands for this loop. turnPower is NaN when the assist is not commanding rotation. */
    public static final class Output {
        public final State state;
        public final boolean engaged;
        public final double turnPower;
        public final boolean stopperOpen;
        public final boolean feedIntake;
        public final EnumSet<ShotReadiness.Inhibit> inhibits;

        Output(State state, boolean engaged, double turnPower, boolean stopperOpen, boolean feedIntake,
               EnumSet<ShotReadiness.Inhibit> inhibits) {
            this.state = state;
            this.engaged = engaged;
            this.turnPower = turnPower;
            this.stopperOpen = stopperOpen;
            this.feedIntake = feedIntake;
            this.inhibits = inhibits;
        }
    }

    /** Gains and timeouts (FrostyConfig.Aim / Feed). */
    public static final class Tuning {
        public final double kP, kS, maxTurn, enterTolDeg, driverOverride;
        public final double acquireTimeoutMs, alignTimeoutMs, recoverTimeoutMs, maxFeedMs, servoTravelMs;

        public Tuning(double kP, double kS, double maxTurn, double enterTolDeg, double driverOverride,
                      double acquireTimeoutMs, double alignTimeoutMs, double recoverTimeoutMs,
                      double maxFeedMs, double servoTravelMs) {
            this.kP = kP;
            this.kS = kS;
            this.maxTurn = maxTurn;
            this.enterTolDeg = enterTolDeg;
            this.driverOverride = driverOverride;
            this.acquireTimeoutMs = acquireTimeoutMs;
            this.alignTimeoutMs = alignTimeoutMs;
            this.recoverTimeoutMs = recoverTimeoutMs;
            this.maxFeedMs = maxFeedMs;
            this.servoTravelMs = servoTravelMs;
        }
    }

    private final Tuning tu;
    private final ShotReadiness readiness;
    private final EventLog log;
    private final String source;   // "teleop" or "auto", logged

    private State state = State.MANUAL;
    private long stateSince;
    private boolean overrideLatched = false;
    private long stopperOpenedAt = Long.MIN_VALUE;
    private long stopperClosedAt = Long.MIN_VALUE;
    private long tipSeenAt = Long.MIN_VALUE;
    private String faultReason = null;
    private boolean lastPermitted = false;
    private int feedWindows = 0;
    private long lastTick = Long.MIN_VALUE;
    private static final long TICK_PERIOD_NANOS = 50 * MonoClock.NANOS_PER_MS;   // 20 Hz while engaged

    public ShootingAssist(Tuning tuning, ShotReadiness readiness, EventLog log, String source, long now) {
        this.tu = tuning;
        this.readiness = readiness;
        this.log = log;
        this.source = source;
        this.stateSince = now;
    }

    public Output update(Inputs in, long now) {
        // ---- release, override and cancellation are checked first, every loop
        if (!in.requested) overrideLatched = false;
        if (state != State.MANUAL) {
            if (!in.requested) {
                to(State.MANUAL, "released", now);
            } else if (Math.abs(in.driverTurnStick) > tu.driverOverride) {
                overrideLatched = true;
                log.emit(LogEvent.of("driver_override", now).put("source", source).put("stick", in.driverTurnStick));
                to(State.MANUAL, "driver_override", now);
            }
        } else if (in.requested && !overrideLatched) {
            readiness.reset();
            to(State.ACQUIRE, "requested", now);
        }

        boolean feederReady = stopperClosedAt == Long.MIN_VALUE || ms(now - stopperClosedAt) >= tu.servoTravelMs
                || state == State.FEED;
        ShotReadiness.Result r = readiness.evaluate(new ShotReadiness.Inputs(in.requested && state != State.MANUAL,
                in.targetValid, in.aimErrorDeg, in.hiveObserved, in.hiveState, in.flywheelCalibrated,
                in.flywheelReady, feederReady), now);
        if (r.permitted != lastPermitted) {
            log.emit(LogEvent.of("feed_permission", now).put("source", source).put("permitted", r.permitted)
                    .put("inhibits", r.inhibits.toString()).put("aim_err_deg", in.aimErrorDeg)
                    .put("hive", String.valueOf(in.hiveState)));
            lastPermitted = r.permitted;
        }
        if (in.hiveObserved && in.hiveState == HiveObservation.State.MOVING && tipSeenAt == Long.MIN_VALUE
                && state != State.MANUAL) {
            tipSeenAt = now;
        }

        double elapsed = ms(now - stateSince);
        switch (state) {
            case MANUAL:
            case FAULT:
                break;
            case ACQUIRE:
                if (in.targetValid) to(State.ALIGN, "target acquired", now);
                else if (elapsed > tu.acquireTimeoutMs) fault("no target within acquire timeout", now);
                break;
            case ALIGN:
                if (r.conditionsMet) to(State.READY, "all conditions met", now);
                else if (elapsed > tu.alignTimeoutMs) fault("not ready within align timeout: " + r.inhibits, now);
                break;
            case READY:
                if (!r.conditionsMet) to(State.ALIGN, "lost: " + r.inhibits, now);
                else if (r.permitted) {
                    feedWindows++;
                    to(State.FEED, "stable for dwell", now);
                }
                break;
            case FEED:
                if (!r.conditionsMet) {
                    boolean committed = stopperOpenedAt != Long.MIN_VALUE && ms(now - stopperOpenedAt) >= tu.servoTravelMs;
                    log.emit(LogEvent.of("feed_abort", now).put("source", source).put("inhibits", r.inhibits.toString())
                            .put("stopper_open_ms", stopperOpenedAt == Long.MIN_VALUE ? 0 : ms(now - stopperOpenedAt))
                            .put("committed_launch_possible", committed));
                    to(State.RECOVER, "readiness lost during feed: " + r.inhibits, now);
                } else if (elapsed > tu.maxFeedMs) {
                    // Bounded: close, let the flywheel recover, and require a fresh dwell before
                    // the next window (no unbounded feeding even while the button is held).
                    readiness.restartDwell();
                    to(State.READY, "feed window complete (bounded)", now);
                }
                break;
            case RECOVER:
                if (r.conditionsMet) {
                    if (tipSeenAt != Long.MIN_VALUE) {
                        log.emit(LogEvent.of("recovery_time", now).put("source", source)
                                .put("tip_to_ready_ms", ms(now - tipSeenAt)));
                        tipSeenAt = Long.MIN_VALUE;
                    }
                    to(State.READY, "readiness restored", now);
                } else if (elapsed > tu.recoverTimeoutMs) {
                    fault("not recovered within timeout: " + r.inhibits, now);
                }
                break;
            default:
                fault("unknown state", now);
        }

        // FAULT is not engaged: the driver gets rotation, stopper and intake back immediately
        // (the assist stays in FAULT, doing nothing, until the button is released).
        boolean engaged = state != State.MANUAL && state != State.FAULT;
        double turn = engaged ? turnPower(in.targetValid ? in.aimErrorDeg : Double.NaN) : Double.NaN;
        boolean open = state == State.FEED;
        trackStopper(open, now);
        if (state != State.MANUAL && (lastTick == Long.MIN_VALUE || now - lastTick >= TICK_PERIOD_NANOS)) {
            lastTick = now;
            log.emit(LogEvent.of("assist_tick", now).put("source", source).put("state", state.name())
                    .put("aim_err_deg", in.aimErrorDeg).put("target_valid", in.targetValid)
                    .put("hive", String.valueOf(in.hiveState)).put("fly_ready", in.flywheelReady)
                    .put("conditions_met", r.conditionsMet).put("permitted", r.permitted)
                    .put("turn", turn).put("stopper_open", open));
        }
        return new Output(state, engaged, turn, open, open, r.inhibits);
    }

    /** Immediate stop (OpMode stop, auto timeout). Returns to MANUAL with the stopper closed. */
    public void cancel(String reason, long now) {
        if (state != State.MANUAL) to(State.MANUAL, "cancel: " + reason, now);
        trackStopper(false, now);
    }

    /** P + static-friction feedforward on the aim error; 0 inside the enter tolerance; 0 with no target. */
    double turnPower(double errDeg) {
        if (Double.isNaN(errDeg) || Math.abs(errDeg) <= tu.enterTolDeg) return 0;
        double p = tu.kP * errDeg + Math.signum(errDeg) * tu.kS;
        return Math.max(-tu.maxTurn, Math.min(tu.maxTurn, p));
    }

    private void trackStopper(boolean open, long now) {
        if (open && stopperOpenedAt == Long.MIN_VALUE) {
            stopperOpenedAt = now;
            log.emit(LogEvent.of("feed_cmd", now).put("source", source).put("open", true).put("window", feedWindows));
        } else if (!open && stopperOpenedAt != Long.MIN_VALUE) {
            log.emit(LogEvent.of("feed_cmd", now).put("source", source).put("open", false)
                    .put("open_ms", ms(now - stopperOpenedAt)));
            stopperOpenedAt = Long.MIN_VALUE;
            stopperClosedAt = now;
        }
    }

    private void fault(String why, long now) {
        faultReason = why;
        log.emit(LogEvent.of("fault", now).put("source", source).put("component", "shooting_assist").put("why", why));
        to(State.FAULT, why, now);
    }

    private void to(State next, String why, long now) {
        if (next == state) return;
        log.emit(LogEvent.of("shoot_state", now).put("source", source).put("from", state.name()).put("to", next.name())
                .put("reason", why).put("in_state_ms", ms(now - stateSince)));
        state = next;
        stateSince = now;
        if (next == State.MANUAL) tipSeenAt = Long.MIN_VALUE;
    }

    public State state() { return state; }

    public String faultReason() { return faultReason; }

    public int feedWindows() { return feedWindows; }

    private static double ms(long nanos) {
        return nanos / (double) MonoClock.NANOS_PER_MS;
    }
}
