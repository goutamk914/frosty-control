package org.firstinspires.ftc.teamcode.frosty.shooting;

import org.firstinspires.ftc.teamcode.frosty.core.HysteresisBand;
import org.firstinspires.ftc.teamcode.frosty.core.StableTimer;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;

import java.util.EnumSet;

/**
 * The feed-permission rule, in one place. Feeding is permitted only when EVERY condition
 * holds and has held continuously for the calibrated dwell:
 * <ul>
 *   <li>assist still requested (driver holding the button, or the auto action active)</li>
 *   <li>a fresh, usable target observation</li>
 *   <li>HIVE state READY (or, only if explicitly enabled, unobserved without a camera)</li>
 *   <li>aim error inside the alignment band (hysteresis: enter / exit tolerances)</li>
 *   <li>flywheel speed calibrated and inside its ready band (measured, not assumed)</li>
 *   <li>feeder ready (stopper not mid-travel)</li>
 * </ul>
 * Every condition that fails is reported, so the log shows ALL inhibit reasons, not just one.
 */
public final class ShotReadiness {

    public enum Inhibit {
        NOT_REQUESTED, NO_TARGET, HIVE_UNOBSERVED, HIVE_NOT_READY, NOT_ALIGNED,
        FLYWHEEL_UNCALIBRATED, FLYWHEEL_NOT_READY, FEEDER_NOT_READY, NOT_STABLE
    }

    /** One loop's inputs. */
    public static final class Inputs {
        public final boolean requested;
        public final boolean targetValid;
        public final double aimErrorDeg;
        /** False when no camera is observing the HIVE (e.g. Frosty without a Limelight). */
        public final boolean hiveObserved;
        public final HiveObservation.State hiveState;
        public final boolean flywheelCalibrated;
        public final boolean flywheelReady;
        public final boolean feederReady;

        public Inputs(boolean requested, boolean targetValid, double aimErrorDeg, boolean hiveObserved,
                      HiveObservation.State hiveState, boolean flywheelCalibrated, boolean flywheelReady,
                      boolean feederReady) {
            this.requested = requested;
            this.targetValid = targetValid;
            this.aimErrorDeg = aimErrorDeg;
            this.hiveObserved = hiveObserved;
            this.hiveState = hiveState;
            this.flywheelCalibrated = flywheelCalibrated;
            this.flywheelReady = flywheelReady;
            this.feederReady = feederReady;
        }
    }

    /** Result: conditionsMet ignores the dwell; permitted includes it. */
    public static final class Result {
        public final EnumSet<Inhibit> inhibits;
        public final boolean conditionsMet;
        public final boolean permitted;
        public final boolean aligned;

        Result(EnumSet<Inhibit> inhibits, boolean conditionsMet, boolean permitted, boolean aligned) {
            this.inhibits = inhibits;
            this.conditionsMet = conditionsMet;
            this.permitted = permitted;
            this.aligned = aligned;
        }
    }

    private final HysteresisBand aim;
    private final StableTimer dwell;
    private final boolean allowUnobservedHive;

    public ShotReadiness(double enterTolDeg, double exitTolDeg, long dwellNanos, boolean allowUnobservedHive) {
        this.aim = new HysteresisBand(enterTolDeg, exitTolDeg);
        this.dwell = new StableTimer(dwellNanos);
        this.allowUnobservedHive = allowUnobservedHive;
    }

    public Result evaluate(Inputs in, long now) {
        EnumSet<Inhibit> inh = EnumSet.noneOf(Inhibit.class);
        if (!in.requested) inh.add(Inhibit.NOT_REQUESTED);
        if (!in.targetValid) inh.add(Inhibit.NO_TARGET);
        if (!in.hiveObserved) {
            if (!allowUnobservedHive) inh.add(Inhibit.HIVE_UNOBSERVED);
        } else if (in.hiveState != HiveObservation.State.READY) {
            inh.add(Inhibit.HIVE_NOT_READY);
        }
        boolean aligned = aim.update(in.targetValid ? in.aimErrorDeg : Double.NaN);
        if (!aligned) inh.add(Inhibit.NOT_ALIGNED);
        if (!in.flywheelCalibrated) inh.add(Inhibit.FLYWHEEL_UNCALIBRATED);
        else if (!in.flywheelReady) inh.add(Inhibit.FLYWHEEL_NOT_READY);
        if (!in.feederReady) inh.add(Inhibit.FEEDER_NOT_READY);
        boolean met = inh.isEmpty();
        boolean permitted = dwell.update(met, now);
        if (met && !permitted) inh.add(Inhibit.NOT_STABLE);
        return new Result(inh, met, permitted, aligned);
    }

    /** Require the full dwell again (after a feed window ends), keeping the alignment state. */
    public void restartDwell() {
        dwell.reset();
    }

    /** Forget alignment/dwell history (on (re)engagement). */
    public void reset() {
        aim.reset();
        dwell.reset();
    }
}
