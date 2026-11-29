package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * One rotating turret for Team Absolute Zero - BioBuzz 2026-2027.
 * <p>
 * A motor turns a shooter left/right so it can face the goal without turning the robot.
 * Angle is relative to the robot's front: 0 = straight ahead, positive = counter-clockwise
 * (left), matching Pedro's heading convention. Position control runs on the hub firmware
 * (RUN_TO_POSITION); the {@link ShooterModule} computes the angle and calls
 * {@link #setAngle} every loop.
 * <p>
 * !! The encoder zeroes at init: every turret MUST be facing straight ahead when the
 * OpMode is initialized, or its angles will be off by that amount.
 */
public class Turret {

    /**
     * Encoder ticks per degree of turret rotation = motor ticks/rev x gear ratio / 360.
     * TODO(hardware): default assumes a goBILDA 435 RPM motor (384.5 ticks/rev) driving the
     * turret 1:1. Measure in the Scorer Test: set 90 deg and check it's really 90.
     */
    public static final double TICKS_PER_DEGREE = 384.5 / 360.0;
    /** Travel limits each way from straight ahead, degrees. TODO(hardware): set to the real limits. */
    public static final double MIN_ANGLE_DEG = -90;
    public static final double MAX_ANGLE_DEG = 90;
    /** Max power while moving to a target. */
    public static final double MOVE_POWER = 0.8;
    /** "Aimed" when within this many degrees of the target. */
    public static final double ALIGNED_TOLERANCE_DEG = 2.0;

    private final DcMotorEx motor;
    private double targetDeg = 0;
    private boolean atLimit = false;

    /** @param motorName configuration name of the turret motor (encoder must be plugged in) */
    public Turret(HardwareMap hardwareMap, String motorName, DcMotorSimple.Direction direction) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // turret must face forward now
        motor.setTargetPosition(0);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MOVE_POWER);
    }

    /** Point at this angle (degrees from robot-forward, + = left), clamped to the travel. */
    public void setAngle(double degrees) {
        double clamped = Math.max(MIN_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, degrees));
        atLimit = clamped != degrees;
        targetDeg = clamped;
        int ticks = (int) Math.round(targetDeg * TICKS_PER_DEGREE);
        if (ticks != motor.getTargetPosition())
            motor.setTargetPosition(ticks);
    }

    /** Current angle, degrees (bulk-read encoder). */
    public double getAngle() {
        return motor.getCurrentPosition() / TICKS_PER_DEGREE;
    }

    public double getTargetAngle() { return targetDeg; }

    /** Within {@link #ALIGNED_TOLERANCE_DEG} of the target, and the target wasn't clamped. */
    public boolean isAligned() {
        return !atLimit && Math.abs(getAngle() - targetDeg) <= ALIGNED_TOLERANCE_DEG;
    }

    /** The requested angle was past the travel limit — the robot must turn toward the goal. */
    public boolean isAtLimit() { return atLimit; }

    /** Cut power (end of OpMode). */
    public void stop() {
        motor.setPower(0);
    }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%.1f -> %.1f deg%s%s", getAngle(), targetDeg,
                isAligned() ? " AIMED" : "", atLimit ? " AT LIMIT: turn robot" : "");
    }
}
