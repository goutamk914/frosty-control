package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Ramp subsystem for Team Absolute Zero - BioBuzz 2026-2027.
 * <p>
 * Carries balls from the intake up to the {@link Stopper} and into the shooter.
 * Same role and speeds as DECODE's Conveyor.
 * <p>
 * Hardware Configuration:
 * - Motor: "ramp"
 */
public class Ramp {

    public static final String MOTOR_NAME = "ramp";

    public static final double FORWARD_SPEED = 1.0;    // carrying balls up
    public static final double REVERSE_SPEED = -0.9;   // unjamming / ejecting
    public static final double SLOW_SPEED = 0.75;      // testing

    public enum RampState { RUNNING_FORWARD, RUNNING_REVERSE, STOPPED }

    private final DcMotorEx motor;
    private RampState state = RampState.STOPPED;

    public Ramp(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        // TODO(hardware): flip if the ramp runs backward.
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    public void start() {
        setPower(FORWARD_SPEED);
    }

    public void reverse() {
        setPower(REVERSE_SPEED);
    }

    public void stop() {
        setPower(0);
    }

    public void setPower(double power) {
        motor.setPower(power);
        if (power > 0.1)
            state = RampState.RUNNING_FORWARD;
        else if (power < -0.1)
            state = RampState.RUNNING_REVERSE;
        else
            state = RampState.STOPPED;
    }

    public RampState getState() { return state; }

    public boolean isRunning() { return state != RampState.STOPPED; }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%s %.2f", state, motor.getPower());
    }
}
