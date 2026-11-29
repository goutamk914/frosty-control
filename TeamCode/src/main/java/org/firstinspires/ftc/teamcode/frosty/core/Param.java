package org.firstinspires.ftc.teamcode.frosty.core;

/**
 * One named tunable value with its unit, an explanation, and where the number came from.
 * <p>
 * Status is the point of this class: a value is either a PROVISIONAL guess (a starting
 * point, a DECODE value, or a placeholder), taken FROM_MANUAL (the BIOBUZZ competition
 * manual), or MEASURED on Frosty (with {@link #source} saying who/when/how). Features refuse
 * to enable themselves while any value they depend on is still PROVISIONAL
 * ({@link FrostyConfig#allCalibrated}).
 * <p>
 * A value of NaN means "not measured, no safe default exists": code reading it must fail
 * safe (for example, a NaN flywheel ready speed means "never ready").
 */
public final class Param {

    public enum Status { PROVISIONAL, FROM_MANUAL, MEASURED }

    public final String name;
    public final double value;
    public final String unit;
    public final Status status;
    /** Who/when/how for MEASURED, manual section for FROM_MANUAL, reasoning for PROVISIONAL. */
    public final String source;
    public final String meaning;

    private Param(String name, double value, String unit, Status status, String source, String meaning) {
        this.name = name;
        this.value = value;
        this.unit = unit;
        this.status = status;
        this.source = source;
        this.meaning = meaning;
    }

    public static Param provisional(String name, double value, String unit, String source, String meaning) {
        return new Param(name, value, unit, Status.PROVISIONAL, source, meaning);
    }

    public static Param fromManual(String name, double value, String unit, String section, String meaning) {
        return new Param(name, value, unit, Status.FROM_MANUAL, section, meaning);
    }

    public static Param measured(String name, double value, String unit, String source, String meaning) {
        return new Param(name, value, unit, Status.MEASURED, source, meaning);
    }

    /** Usable for an enabled feature: measured or from the manual, and not NaN. */
    public boolean isCalibrated() {
        return status != Status.PROVISIONAL && !Double.isNaN(value);
    }

    /** Value converted from ms to ns (for params whose unit is "ms"). */
    public long nanos() {
        return (long) (value * MonoClock.NANOS_PER_MS);
    }

    public double rad() {
        return Math.toRadians(value);
    }

    @Override
    public String toString() {
        return name + "=" + value + " " + unit + " [" + status + "]";
    }
}
