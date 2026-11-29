package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * One flywheel (shooter wheel) for Team Absolute Zero - BioBuzz 2026-2027.
 * <p>
 * DECODE's Shooter, cut down to ONE motor so a robot can have one or two of them
 * (see {@link ShooterModule}). Runs continuously at a velocity set from the distance to
 * the goal; the velocity PIDF runs on the hub firmware, so no per-loop control is needed.
 * <p>
 * TODO(tune): every velocity and the PIDF gains are DECODE's, which were tuned with TWO
 * motors on a different flywheel. Re-tune with the Scorer Test, then re-verify on the field.
 */
public class Shooter {

    // Distance -> velocity model (DECODE's two field-calibrated anchors). Velocity is a
    // straight line between them, so it's continuous in distance (no zone flip-flop).
    // Units: encoder ticks/sec (6000 RPM motor = 28 ticks/rev, max ~2800).
    public static final double DIST_CLOSE = 63.75, VEL_CLOSE = 1105;
    public static final double DIST_FAR   = 120.0, VEL_FAR   = 1410;
    private static final double DIST_VEL_SLOPE = (VEL_FAR - VEL_CLOSE) / (DIST_FAR - DIST_CLOSE);
    // Clamp to the tested envelope so a garbage distance can't command an absurd velocity.
    private static final double VEL_MIN = 1050, VEL_MAX = 1450;
    /** Spin-up velocity before the first distance is known. */
    public static final double DEFAULT_VELOCITY = VEL_CLOSE;

    // PIDF for velocity control (DECODE PracticeBot2025, two motors). TODO(tune): kF especially.
    private static final double kP = 200.0;
    private static final double kI = 1.5;
    private static final double kD = 0.25;
    private static final double kF = 11.7;

    /** Ready window around the target: looser above than below (overspeed shoots fine). */
    public static final double READY_BELOW = 40, READY_ABOVE = 45;

    // ===== MEASURED TOP SPEED =====
    // If the flywheel can't reach the distance target (weak motor, low battery, untuned PIDF),
    // "at speed" falls back to the top speed it actually reaches: ready once it stops
    // speeding up and is within READY_BELOW of that top speed.
    /** Speed is compared every RISE_WINDOW_S; a gain above RISE_TOL means still spinning up. */
    public static final double RISE_WINDOW_S = 0.25, RISE_TOL = 50;   // s, ticks/sec
    /** The learned top speed drifts down this fast while steady, so battery sag is followed. */
    public static final double TOP_SPEED_DECAY = 25;                  // ticks/sec per second
    /** Below this the reading is treated as broken (encoder unplugged / reversed): never ready. */
    public static final double MIN_TOP_SPEED = 200;                   // ticks/sec

    private final DcMotorEx wheel;

    private double targetVelocity = DEFAULT_VELOCITY;
    private double lastCommandedVelocity = Double.NaN;  // last value actually written to the motor
    private double lastVelocity = 0;                    // wheel velocity cached by update()
    private boolean isRunning = false;

    private double topSpeed = 0;           // highest speed reached, slowly decaying while steady
    private boolean spinningUp = true;     // speed still rising (checked once per RISE_WINDOW_S)
    private double windowStartVelocity = 0;
    private final ElapsedTime windowTimer = new ElapsedTime();
    private final ElapsedTime decayTimer = new ElapsedTime();

    /** @param motorName configuration name of the flywheel motor (encoder must be plugged in) */
    public Shooter(HardwareMap hardwareMap, String motorName, DcMotorSimple.Direction direction) {
        wheel = hardwareMap.get(DcMotorEx.class, motorName);
        wheel.setDirection(direction);
        wheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // flywheel coasts down
        wheel.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    /** Command a velocity. Skips the bus write when unchanged, so it's cheap every loop. */
    public void setVelocity(double velocity) {
        targetVelocity = velocity;
        if (isRunning)
            write(velocity);
    }

    private void write(double velocity) {
        if (velocity != lastCommandedVelocity) {
            wheel.setVelocity(velocity);
            lastCommandedVelocity = velocity;
        }
    }

    /** Velocity for this distance (inches) from the shooter to the target, clamped. */
    public void setRelativeVelocity(double distance) {
        double v = VEL_CLOSE + DIST_VEL_SLOPE * (distance - DIST_CLOSE);
        setVelocity(Math.max(VEL_MIN, Math.min(VEL_MAX, v)));
    }

    /** Start spinning at the current target velocity. */
    public void start() {
        isRunning = true;
        spinningUp = true;
        windowStartVelocity = lastVelocity;
        windowTimer.reset();
        write(targetVelocity);
    }

    public void stop() {
        isRunning = false;
        write(0);
    }

    /** Refresh the cached velocity and the measured top speed. Call once per loop. */
    public void update() {
        lastVelocity = wheel.getVelocity();
        double dt = decayTimer.seconds();
        decayTimer.reset();

        if (windowTimer.seconds() >= RISE_WINDOW_S) {
            spinningUp = lastVelocity - windowStartVelocity > RISE_TOL;
            windowStartVelocity = lastVelocity;
            windowTimer.reset();
        }

        if (lastVelocity > topSpeed)
            topSpeed = lastVelocity;
        else if (isRunning && !spinningUp)
            topSpeed = Math.max(lastVelocity, topSpeed - TOP_SPEED_DECAY * dt);
    }

    /** The speed the flywheel is aiming for now: the distance target, capped at its measured top speed. */
    public double getReadyVelocity() {
        return Math.min(targetVelocity, topSpeed);
    }

    /**
     * At speed, using the velocity cached by the last {@link #update()}: done speeding up and
     * within the ready window of the target, or of the measured top speed if that is lower.
     */
    public boolean isAtSpeed() {
        if (!isRunning || spinningUp || topSpeed < MIN_TOP_SPEED)
            return false;
        double goal = getReadyVelocity();
        if (lastVelocity <= goal)
            return goal - lastVelocity < READY_BELOW;
        return lastVelocity - targetVelocity < READY_ABOVE;
    }

    public boolean isRunning() { return isRunning; }

    public double getTargetVelocity() { return targetVelocity; }

    /** Highest speed reached (decays slowly while steady), ticks/sec. */
    public double getTopSpeed() { return topSpeed; }

    /** Speed still rising, so not ready yet. */
    public boolean isSpinningUp() { return spinningUp; }

    /** Velocity as of the last {@link #update()}. */
    public double getVelocity() { return lastVelocity; }

    /** Motor current, amps. Not part of the bulk read — don't call every loop. */
    public double getCurrent() { return wheel.getCurrent(CurrentUnit.AMPS); }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%.0f / %.0f (top %.0f) %s", lastVelocity, targetVelocity, topSpeed,
                !isRunning ? "off" : isAtSpeed() ? "AT SPEED" : spinningUp ? "spinning up" : "below speed");
    }
}
