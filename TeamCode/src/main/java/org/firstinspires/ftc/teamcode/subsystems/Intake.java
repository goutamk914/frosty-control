package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Intake subsystem for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * One intake motor plus two distance sensors that count balls in and out
 * (see {@link BallCounter}). The robot holds at most {@link BallCounter#MAX_BALLS}.
 *
 * Hardware configuration names:
 *   - "intake"      motor
 *   - "entrySensor" distance sensor at the intake mouth (REV 2m ToF or Color Sensor V3)
 *   - "exitSensor"  distance sensor where balls leave the robot
 *
 * Call {@link #update()} exactly ONCE per loop — it reads the sensors, updates the
 * count, and auto-stops collecting once full.
 *
 * Usage:
 *   intake.collect();          // pull balls in (stops itself at 4)
 *   intake.feed();             // push stored balls toward the exit
 *   intake.eject();            // reverse out the mouth
 *   intake.update();           // every loop
 *   intake.getCount();         // 0..4
 */
public class Intake {

    public static final double COLLECT_POWER = 1.0;
    public static final double FEED_POWER = 0.8;
    public static final double EJECT_POWER = 0.7;

    /**
     * After the last ball is counted, keep collecting this long so it seats fully,
     * then stop so the mouth can't grab an extra (possibly penalized) ball.
     */
    public static final double SEAT_TIME_S = 0.25;

    /**
     * Distance sensors are slow blocking I2C reads (not covered by bulk caching), so
     * each sensor is read at most once per interval. A ball dwells in front of a sensor
     * far longer than this, so nothing is missed. Lower = more responsive, slower loop.
     */
    private static final double SENSOR_POLL_INTERVAL_S = 0.02;

    public enum State { COLLECTING, FEEDING, EJECTING, STOPPED }

    private final DcMotorEx motor;
    private final DistanceSensor entrySensor;
    private final DistanceSensor exitSensor;
    private final BallCounter counter = new BallCounter();

    private State state = State.STOPPED;
    private boolean autoStopWhenFull = true;
    private final ElapsedTime fullTimer = new ElapsedTime();
    private boolean wasFull = false;

    private final ElapsedTime pollTimer = new ElapsedTime();
    private double lastEntryDistance = Double.MAX_VALUE;
    private double lastExitDistance = Double.MAX_VALUE;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        // TODO(hardware): flip if collect() spins the wrong way.
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        entrySensor = hardwareMap.get(DistanceSensor.class, "entrySensor");
        exitSensor = hardwareMap.get(DistanceSensor.class, "exitSensor");
    }

    // ===== Commands =====

    /** Pull balls in. Ignored while full (with auto-stop on) so it can't over-collect. */
    public void collect() {
        if (autoStopWhenFull && counter.isFull() && fullTimer.seconds() >= SEAT_TIME_S) {
            stop();
            return;
        }
        set(State.COLLECTING, COLLECT_POWER);
    }

    /** Run inward to push stored balls out through the exit (scoring). Never auto-stops. */
    public void feed() {
        set(State.FEEDING, FEED_POWER);
    }

    /** Reverse balls back out the mouth. */
    public void eject() {
        set(State.EJECTING, -EJECT_POWER);
    }

    public void stop() {
        set(State.STOPPED, 0);
    }

    private void set(State newState, double power) {
        state = newState;
        motor.setPower(power);
    }

    /** Driver override: when false, collect() keeps running even with 4 balls. */
    public void setAutoStopWhenFull(boolean enabled) {
        autoStopWhenFull = enabled;
    }

    // ===== Loop =====

    /** Read sensors, update the ball count, auto-stop when full. Call once per loop. */
    public void update() {
        if (pollTimer.seconds() >= SENSOR_POLL_INTERVAL_S) {
            lastEntryDistance = entrySensor.getDistance(DistanceUnit.INCH);
            lastExitDistance = exitSensor.getDistance(DistanceUnit.INCH);
            pollTimer.reset();
            counter.update(lastEntryDistance, lastExitDistance, direction());
        }

        boolean full = counter.isFull();
        if (full && !wasFull)
            fullTimer.reset();
        wasFull = full;

        if (autoStopWhenFull && full && state == State.COLLECTING && fullTimer.seconds() >= SEAT_TIME_S)
            stop();
    }

    private BallCounter.Direction direction() {
        switch (state) {
            case COLLECTING:
            case FEEDING:
                return BallCounter.Direction.IN;
            case EJECTING:
                return BallCounter.Direction.OUT;
            default:
                return BallCounter.Direction.STOPPED;
        }
    }

    // ===== Queries =====

    public int getCount() { return counter.getCount(); }

    public boolean isFull() { return counter.isFull(); }

    public boolean isEmpty() { return counter.isEmpty(); }

    /** Set the count directly (e.g. preloaded balls at the start of auto). */
    public void setCount(int count) { counter.setCount(count); }

    public State getState() { return state; }

    public boolean isCollecting() { return state == State.COLLECTING; }

    /** Last entry reading, inches (cached — no hardware read). */
    public double getEntryDistance() { return lastEntryDistance; }

    /** Last exit reading, inches (cached — no hardware read). */
    public double getExitDistance() { return lastExitDistance; }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%s | balls %d/%d | entry %.1fin%s | exit %.1fin%s",
                state, counter.getCount(), BallCounter.MAX_BALLS,
                lastEntryDistance, counter.isEntryBlocked() ? "*" : "",
                lastExitDistance, counter.isExitBlocked() ? "*" : "");
    }
}
