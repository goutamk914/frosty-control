package org.firstinspires.ftc.teamcode.doubleshooter.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Stopper subsystem for Team Absolute Zero - BioBuzz 2026-2027.
 * Same code as DECODE's Trigger (the ball stopper), renamed.
 *
 * Controls a servo-mounted stopper mechanism that:
 * - BLOCKS artifacts from entering the shooter when in HOLD position
 * - RELEASES and PUSHES artifacts into the shooter when in FIRE position
 *
 * Hardware Configuration:
 *   - Servo: "stopper" (Standard 180° servo)
 *
 * Usage:
 *   Stopper stopper = new Stopper(hardwareMap);
 *   stopper.hold();              // Block position (default)
 *   stopper.fire();              // Release and push ball
 *   stopper.isReadyToFire();     // Check if stopper has returned to hold
 */
public class Stopper {

    // Servo reference
    private final Servo stopperServo;

    // Servo positions (0.0 to 1.0) - TUNE THESE BASED ON YOUR MECHANICAL SETUP!
    public static final double HOLD_POSITION = 0.9;        // Position that blocks balls (measured with StopperTest)
    public static final double FIRE_POSITION = 0.5;     // Position that releases balls (measured with StopperTest)

    // Timing for auto-return to hold position
    private static final double AUTO_RETURN_TIME = 0.3;  // Seconds to wait before returning to hold
    private final ElapsedTime fireTimer;
    private boolean autoReturnEnabled = true;

    // Current state
    private StopperState currentState = StopperState.HOLD;

    // Stopper states
    public enum StopperState {
        HOLD,     // Blocking position - ball held back
        FIRE,     // Release position - ball pushed into shooter
        MOVING    // Transitioning between positions
    }

    /**
     * Constructor - initializes stopper servo
     */
    public Stopper(HardwareMap hardwareMap) {
        this(hardwareMap, "stopper");
    }

    /** One stopper per shooter: pass that shooter's stopper servo name. */
    public Stopper(HardwareMap hardwareMap, String servoName) {
        // Initialize servo
        stopperServo = hardwareMap.get(Servo.class, servoName);

        // Servo direction (adjust if stopper moves backwards)
        stopperServo.setDirection(Servo.Direction.REVERSE);

        // Start in hold position (blocking)
        stopperServo.setPosition(HOLD_POSITION);
        currentState = StopperState.HOLD;

        fireTimer = new ElapsedTime();
    }

    /**
     * Move stopper to HOLD position (blocks balls)
     * This is the default/safe position
     */
    public void hold() {
        stopperServo.setPosition(HOLD_POSITION);
        currentState = StopperState.HOLD;
    }

    /**
     * Move stopper to FIRE position (releases and pushes ball into shooter)
     * If auto-return is enabled, will automatically return to HOLD after delay
     */
    public void fire() {
        stopperServo.setPosition(FIRE_POSITION);
        currentState = StopperState.FIRE;
        fireTimer.reset();
    }

    /**
     * Fire a single shot (will auto-return to HOLD position)
     * This is the primary method for shooting
     */
    public void fireSingleShot() {
        fire();
        autoReturnEnabled = true;
    }

    /**
     * Fire and hold in release position (manual control)
     * Use this if you want to manually control when to return to HOLD
     */
    public void fireAndHold() {
        fire();
        autoReturnEnabled = false;
    }

    /**
     * Update stopper state - handles auto-return to hold position
     * MUST be called in your loop() for auto-return to work!
     */
    public void update() {
        // Auto-return to hold position after firing
        if (currentState == StopperState.FIRE && autoReturnEnabled) {
            if (fireTimer.seconds() > AUTO_RETURN_TIME) {
                hold();
            }
        }
    }

    /**
     * Set custom position for stopper servo
     * @param position Servo position (0.0 to 1.0)
     */
    public void setPosition(double position) {
        stopperServo.setPosition(position);
    }

    /**
     * Get current stopper state
     */
    public StopperState getState() {
        return currentState;
    }

    /**
     * Get current servo position
     */
    public double getPosition() {
        return stopperServo.getPosition();
    }

    /**
     * Check if stopper is in HOLD position (ready to fire)
     */
    public boolean isReadyToFire() {
        return currentState == StopperState.HOLD;
    }

    /**
     * Check if stopper is in FIRE position
     */
    public boolean isFiring() {
        return currentState == StopperState.FIRE;
    }

    /**
     * Check if stopper is/was in FIRE position (alias for isFiring)
     * Used for ball counting - detects when a shot has been fired
     */
    public boolean isFired() {
        return currentState == StopperState.FIRE;
    }

    /**
     * Check if stopper is currently moving
     */
    public boolean isMoving() {
        return currentState == StopperState.MOVING;
    }

    /**
     * Enable auto-return to hold position after firing
     */
    public void enableAutoReturn() {
        autoReturnEnabled = true;
    }

    /**
     * Disable auto-return (manual control)
     */
    public void disableAutoReturn() {
        autoReturnEnabled = false;
    }

    /**
     * Emergency reset - immediately return to hold position
     */
    public void emergencyReset() {
        stopperServo.setPosition(HOLD_POSITION);
        currentState = StopperState.HOLD;
        autoReturnEnabled = true;
    }

    /**
     * Get telemetry data for debugging
     * @return String with stopper status
     */
    public String getTelemetry() {
        String stateSymbol;
        switch (currentState) {
            case HOLD:   stateSymbol = "🔒"; break;  // Locked/holding
            case FIRE:   stateSymbol = "🔥"; break;  // Firing
            case MOVING: stateSymbol = "↻"; break;   // Moving
            default:     stateSymbol = "?"; break;
        }

        String autoReturnStatus = autoReturnEnabled ? "AUTO" : "MANUAL";

        return String.format("%s %s | Pos: %.2f | %s",
            stateSymbol,
            getStateString(),
            getPosition(),
            autoReturnStatus);
    }

    /**
     * Get state as readable string
     */
    private String getStateString() {
        switch (currentState) {
            case HOLD:   return "HOLD";
            case FIRE:   return "FIRE";
            case MOVING: return "MOVING";
            default:     return "UNKNOWN";
        }
    }

    /**
     * Get detailed telemetry with timing information
     */
    public String getDetailedTelemetry() {
        if (currentState == StopperState.FIRE && autoReturnEnabled) {
            double timeRemaining = AUTO_RETURN_TIME - fireTimer.seconds();
            return String.format("🔥 FIRE | Returning in %.2fs", Math.max(0, timeRemaining));
        }
        return getTelemetry();
    }
}
