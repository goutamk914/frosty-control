package org.firstinspires.ftc.teamcode.frosty.opmodes;

import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware.IntakeMode;

/**
 * qual1main.java's ("qual1main TeleOp") gamepad-1 mapping, extracted as pure logic so the new
 * OpModes drive exactly like the competition TeleOp (proven by Qual1mainControlsTest):
 * <pre>
 *   left stick         forward/back (Y) and strafe (X), robot-centric
 *   right stick X      turn
 *   right bumper       press toggles intake ON/OFF
 *   left bumper (hold) eject; also turns the intake toggle off
 *   B (hold)           stopper open (FIRE); release = HOLD
 *   X                  toggle precise (slow) mode, scale 0.35
 * </pre>
 * Outputs use frosty conventions: forward +, LEFT +, CCW +.
 */
public final class Qual1mainControls {

    public static final double PRECISE_SCALE = 0.35;   // qual1main.PRECISE_SCALE

    private boolean precise = false, prevX = false;
    private boolean intakeOn = false, prevRB = false;

    public double forward, left, ccw;
    public IntakeMode intake = IntakeMode.OFF;
    public boolean stopperOpen;

    /** Raw gamepad values as the SDK reports them (stick y is negative when pushed forward). */
    public void update(double leftStickY, double leftStickX, double rightStickX,
                       boolean rightBumper, boolean leftBumper, boolean b, boolean x) {
        if (x && !prevX) precise = !precise;
        prevX = x;
        double scale = precise ? PRECISE_SCALE : 1.0;
        forward = -leftStickY * scale;
        left = -leftStickX * scale;       // qual1main: strafe = +stick x (right); ours is +left
        ccw = -rightStickX * scale;       // qual1main: turn = +stick x (clockwise); ours is +CCW

        if (rightBumper && !prevRB) intakeOn = !intakeOn;
        prevRB = rightBumper;
        if (leftBumper) {
            intakeOn = false;
            intake = IntakeMode.EJECT;
        } else {
            intake = intakeOn ? IntakeMode.COLLECT : IntakeMode.OFF;
        }
        stopperOpen = b;
    }

    public boolean precise() { return precise; }

    public boolean intakeToggleOn() { return intakeOn; }
}
