package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Intake subsystem for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * One intake motor plus two continuous-rotation servos that spin inward (same hardware
 * and settings as qual1main.java). Optionally two distance sensors count balls in and out
 * (see {@link BallCounter}); without them the count stays 0 and nothing auto-stops.
 *
 * Hardware configuration names:
 *   - "intake"                   motor
 *   - "leftServo", "rightServo"  CR servos facing each other (right one reversed)
 *   - "entrySensor", "exitSensor"  OPTIONAL distance sensors (REV 2m ToF or Color Sensor V3)
 *
 * Call {@link #update()} exactly ONCE per loop.
 */
public class Intake {

    public static final double COLLECT_POWER = 1.0;
    public static final double FEED_POWER = 1.0;
    public static final double EJECT_POWER = 0.7;
    public static final double SERVO_POWER = 1.0;
    /**
     * CR servo pulse range. The SDK default (600-2400 us) never reaches full speed on most
     * servos; 500-2500 us gives full speed at power 1.0 (as in qual1main.java).
     */
    private static final PwmControl.PwmRange SERVO_PWM_RANGE = new PwmControl.PwmRange(500, 2500);

    /**
     * After the last ball is counted, keep collecting this long so it seats fully,
     * then stop so the mouth can't grab an extra (possibly penalized) ball.
     */
    public static final double SEAT_TIME_S = 0.25;
    /** Distance sensors are slow blocking I2C reads, so each is read at most this often. */
    private static final double SENSOR_POLL_INTERVAL_S = 0.02;

    public enum State { COLLECTING, FEEDING, EJECTING, STOPPED }

    private final DcMotorEx motor;
    private final CRServo leftServo, rightServo;
    private final DistanceSensor entrySensor;   // null when not configured
    private final DistanceSensor exitSensor;    // null when not configured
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
        // Same direction as qual1main.java. TODO(hardware): flip if collect() spins the wrong way.
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        // The servos face each other, so one is reversed: positive power = both spin inward.
        leftServo = hardwareMap.get(CRServo.class, "leftServo");
        rightServo = hardwareMap.get(CRServo.class, "rightServo");
        leftServo.setDirection(DcMotorSimple.Direction.FORWARD);
        rightServo.setDirection(DcMotorSimple.Direction.REVERSE);
        for (CRServo servo : new CRServo[]{leftServo, rightServo})
            if (servo instanceof CRServoImplEx)
                ((CRServoImplEx) servo).setPwmRange(SERVO_PWM_RANGE);

        entrySensor = hardwareMap.tryGet(DistanceSensor.class, "entrySensor");
        exitSensor = hardwareMap.tryGet(DistanceSensor.class, "exitSensor");
    }

    /** true when both ball-count sensors are configured. */
    public boolean hasSensors() {
        return entrySensor != null && exitSensor != null;
    }

    // ===== Commands =====

    /** Pull balls in. Ignored while full (with auto-stop on) so it can't over-collect. */
    public void collect() {
        if (autoStopWhenFull && counter.isFull() && fullTimer.seconds() >= SEAT_TIME_S) {
            stop();
            return;
        }
        set(State.COLLECTING, COLLECT_POWER, SERVO_POWER);
    }

    /** Run inward to push stored balls up to the shooter. Never auto-stops. */
    public void feed() {
        set(State.FEEDING, FEED_POWER, SERVO_POWER);
    }

    /** Reverse balls back out the mouth. */
    public void eject() {
        set(State.EJECTING, -EJECT_POWER, -SERVO_POWER);
    }

    public void stop() {
        set(State.STOPPED, 0, 0);
    }

    private void set(State newState, double motorPower, double servoPower) {
        state = newState;
        motor.setPower(motorPower);
        leftServo.setPower(servoPower);
        rightServo.setPower(servoPower);
    }

    /** Driver override: when false, collect() keeps running even when full. */
    public void setAutoStopWhenFull(boolean enabled) {
        autoStopWhenFull = enabled;
    }

    // ===== Loop =====

    /** Read sensors (if any), update the ball count, auto-stop when full. Call once per loop. */
    public void update() {
        if (hasSensors() && pollTimer.seconds() >= SENSOR_POLL_INTERVAL_S) {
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
        if (!hasSensors())
            return String.format("%s | no ball sensors (count off)", state);
        return String.format("%s | balls %d/%d | entry %.1fin%s | exit %.1fin%s",
                state, counter.getCount(), BallCounter.MAX_BALLS,
                lastEntryDistance, counter.isEntryBlocked() ? "*" : "",
                lastExitDistance, counter.isExitBlocked() ? "*" : "");
    }
}
