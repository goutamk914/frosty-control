package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware.IntakeMode;
import org.firstinspires.ftc.teamcode.frosty.opmodes.Qual1mainControls;
import org.junit.Test;

/**
 * Evidence that the new TeleOp keeps qual1main TeleOp's controls: the same stick inputs give the
 * same four wheel powers as qual1main.java's mixing, and the buttons behave the same.
 */
public class Qual1mainControlsTest {

    /** qual1main.drive() + setDrivePowers(), copied verbatim in arithmetic (FR/BR negated). */
    private static double[] qual1main(double lsy, double lsx, double rsx, boolean precise) {
        double scale = precise ? 0.35 : 1.0;
        double drive = -lsy * scale, strafe = lsx * scale, turn = rsx * scale;
        double fl = drive + strafe + turn, bl = drive - strafe + turn, fr = drive - strafe - turn, br = drive + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        return new double[]{fl / max, bl / max, -fr / max, -br / max};
    }

    /** FrostyHardware.applyDrive() arithmetic on Qual1mainControls output. */
    private static double[] frosty(Qual1mainControls c) {
        double drive = c.forward, s = -c.left, t = -c.ccw;
        double fl = drive + s + t, bl = drive - s + t, fr = drive - s - t, br = drive + s - t;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        return new double[]{fl / max, bl / max, -fr / max, -br / max};
    }

    @Test
    public void wheelPowersMatchQual1mainOverAGridOfInputs() {
        double[] vals = {-1, -0.6, -0.2, 0, 0.3, 0.7, 1};
        for (boolean precise : new boolean[]{false, true}) {
            for (double y : vals) for (double x : vals) for (double r : vals) {
                Qual1mainControls c = new Qual1mainControls();
                if (precise) c.update(0, 0, 0, false, false, false, true);
                c.update(y, x, r, false, false, false, false);
                double[] a = qual1main(y, x, r, precise), b = frosty(c);
                for (int i = 0; i < 4; i++) assertEquals(a[i], b[i], 1e-12);
            }
        }
    }

    @Test
    public void buttonsBehaveLikeQual1main() {
        Qual1mainControls c = new Qual1mainControls();
        c.update(0, 0, 0, true, false, false, false);      // RB press -> intake on
        assertEquals(IntakeMode.COLLECT, c.intake);
        c.update(0, 0, 0, true, false, false, false);      // still held: no re-toggle
        assertEquals(IntakeMode.COLLECT, c.intake);
        c.update(0, 0, 0, false, true, false, false);      // LB: eject and toggle off
        assertEquals(IntakeMode.EJECT, c.intake);
        c.update(0, 0, 0, false, false, false, false);
        assertEquals(IntakeMode.OFF, c.intake);
        c.update(0, 0, 0, false, false, true, false);      // B held = stopper open
        assertTrue(c.stopperOpen);
        c.update(0, 0, 0, false, false, false, false);
        assertFalse(c.stopperOpen);
    }

    @Test
    public void assistHandOverMovesOnlyRotationStopperIntake() throws Exception {
        ActuatorArbiter arb = new ActuatorArbiter(null);
        arb.claimAll(ActuatorArbiter.DRIVER, ActuatorArbiter.Actuator.values());
        java.lang.reflect.Method m = Class.forName("org.firstinspires.ftc.teamcode.frosty.opmodes.FrostyAssistTeleOp")
                .getDeclaredMethod("handOver", ActuatorArbiter.class, boolean.class, boolean.class);
        m.setAccessible(true);
        m.invoke(null, arb, true, false);
        assertEquals("shooting_assist", arb.ownerOf(ActuatorArbiter.Actuator.DRIVE_ROTATION));
        assertEquals("shooting_assist", arb.ownerOf(ActuatorArbiter.Actuator.STOPPER));
        assertEquals(ActuatorArbiter.DRIVER, arb.ownerOf(ActuatorArbiter.Actuator.DRIVE_TRANSLATION));
        assertEquals(ActuatorArbiter.DRIVER, arb.ownerOf(ActuatorArbiter.Actuator.FLYWHEEL));
        m.invoke(null, arb, false, true);
        assertEquals(ActuatorArbiter.DRIVER, arb.ownerOf(ActuatorArbiter.Actuator.DRIVE_ROTATION));
        assertEquals(ActuatorArbiter.DRIVER, arb.ownerOf(ActuatorArbiter.Actuator.STOPPER));
    }
}
