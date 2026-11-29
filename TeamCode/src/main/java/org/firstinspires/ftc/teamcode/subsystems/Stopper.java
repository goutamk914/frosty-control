package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Stopper subsystem for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * Scoring: a standard servo that blocks balls (HOLD) or lets them through (FIRE),
 * plus the intake feeding balls toward it. Same idea as DECODE's Trigger.
 *
 * Hardware configuration name:
 *   - "stopper"  standard 180° servo
 *
 * Usage:
 *   stopper.shoot();  // open + feed — balls go out (call every loop while shooting)
 *   stopper.hold();   // closed — balls stay in (default); leaves the intake alone
 */
public class Stopper {

    // Same servo/values as the robot sets' Stopper. Fine-tune with StopperTest.
    public static final double HOLD_POSITION = 0.9;    // measured on the robot with StopperTest
    public static final double FIRE_POSITION = 0.5;    // measured on the robot with StopperTest

    private final Servo servo;
    private final Intake intake;
    private boolean firing = false;

    /** Servo only — shoot() just opens the servo. For testing the stopper in isolation. */
    public Stopper(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public Stopper(HardwareMap hardwareMap, Intake intake) {
        this.intake = intake;
        servo = hardwareMap.get(Servo.class, "stopper");
        // TODO(hardware): flip if HOLD/FIRE are swapped.
        servo.setDirection(Servo.Direction.REVERSE);
        hold();
    }

    /** Open the servo and feed balls out. */
    public void shoot() {
        servo.setPosition(FIRE_POSITION);
        firing = true;
        if (intake != null)
            intake.feed();
    }

    /** Close the servo. Does not touch the intake, so it can keep collecting/ejecting. */
    public void hold() {
        servo.setPosition(HOLD_POSITION);
        firing = false;
    }

    /** Raw servo position, for tuning HOLD/FIRE. */
    public void setPosition(double position) {
        servo.setPosition(Math.max(0, Math.min(1, position)));
    }

    public double getPosition() {
        return servo.getPosition();
    }

    public boolean isFiring() {
        return firing;
    }

    public String getTelemetry() {
        return String.format("%s (pos %.2f)", firing ? "FIRE" : "HOLD", servo.getPosition());
    }
}
