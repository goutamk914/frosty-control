package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.frosty.FrostyFactory;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyRuntime;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.shooting.FlywheelMonitor;

/**
 * Project 1 calibration: measures Frosty's flywheel speed at the competition power and the
 * speed dip a ball causes. ROBOT DOES NOT DRIVE.
 * <pre>
 *   A            flywheel on/off (starts OFF)
 *   dpad up/down power +/- 0.01 (starts at FrostyConfig.Flywheel.POWER = 0.56)
 *   right bumper intake toggle (to push balls up to the stopper)
 *   B (hold)     open stopper -> shoot
 *   X            operator mark: last shot SCORED (human observation)
 *   Y            operator mark: last shot MISSED
 * </pre>
 * Telemetry shows the steady-state mean/std/min/max over the last window while the stopper is
 * closed — the candidate for READY_SPEED — and the log has every sample and dip for
 * tools/frosty/analyze.py. Record battery voltage on the results sheet; speed depends on it.
 */
@TeleOp(name = "Frosty Flywheel Calibration", group = "Frosty Diagnostics")
public class FrostyFlywheelCalibration extends LinearOpMode {

    private static final long WINDOW_NANOS = 2_000_000_000L;
    private static final long SETTLE_AFTER_CHANGE_NANOS = 1_500_000_000L;

    @Override
    public void runOpMode() {
        FrostyRuntime rt = new FrostyRuntime("FrostyFlywheelCalibration");
        FrostyHardware hw = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(ActuatorArbiter.DRIVER, ActuatorArbiter.Actuator.values());
            FlywheelMonitor fly = FrostyFactory.flywheelMonitor(rt.log);
            Qual1mainControls controls = new Qual1mainControls();
            telemetry.addLine("Flywheel calibration. Robot will NOT drive. A = flywheel on/off.");
            telemetry.addData("Log", rt.telemetryLine());
            telemetry.update();
            waitForStart();

            double power = FrostyConfig.Flywheel.POWER.value;
            boolean on = false, pA = false, pUp = false, pDown = false, pX = false, pY = false;
            long changedAt = rt.clock.nowNanos(), windowStart = changedAt;
            double sum = 0, sumSq = 0, min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
            int n = 0;
            while (opModeIsActive()) {
                long now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                if (gamepad1.a && !pA) { on = !on; changedAt = now; log(rt, "flywheel_on", on ? 1 : 0, now); }
                if (gamepad1.dpad_up && !pUp) { power = Math.min(1, power + 0.01); changedAt = now; log(rt, "power", power, now); }
                if (gamepad1.dpad_down && !pDown) { power = Math.max(0, power - 0.01); changedAt = now; log(rt, "power", power, now); }
                if (gamepad1.x && !pX) rt.mark("shot SCORED (operator)", now);
                if (gamepad1.y && !pY) rt.mark("shot MISSED (operator)", now);
                pA = gamepad1.a; pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down; pX = gamepad1.x; pY = gamepad1.y;

                controls.update(0, 0, 0, gamepad1.right_bumper, gamepad1.left_bumper, gamepad1.b, false);
                hw.setFlywheelPower(ActuatorArbiter.DRIVER, on ? power : 0);
                hw.setIntake(ActuatorArbiter.DRIVER, controls.intake);
                hw.setStopperOpen(ActuatorArbiter.DRIVER, controls.stopperOpen);
                double v = hw.flywheelVelocity();
                fly.update(now, v);
                fly.setFeedOpen(controls.stopperOpen, now);

                boolean steady = on && !controls.stopperOpen && now - changedAt > SETTLE_AFTER_CHANGE_NANOS;
                if (!steady || now - windowStart > WINDOW_NANOS) {
                    if (steady && n > 0) {
                        rt.log.emit(LogEvent.of("flywheel_window", now).put("power", power).put("n", n)
                                .put("mean", sum / n).put("std", Math.sqrt(Math.max(0, sumSq / n - (sum / n) * (sum / n))))
                                .put("min", min).put("max", max));
                    }
                    windowStart = now;
                    sum = sumSq = 0;
                    n = 0;
                    min = Double.MAX_VALUE;
                    max = -Double.MAX_VALUE;
                }
                if (steady) {
                    sum += v; sumSq += v * v; n++;
                    min = Math.min(min, v);
                    max = Math.max(max, v);
                }
                telemetry.addData("Flywheel", "%s power %.2f  speed %.0f ticks/s (%.0f RPM if 28 t/rev 1:1)",
                        on ? "ON" : "off", power, v, FrostyConfig.Flywheel.ticksPerSecToRpm(v));
                telemetry.addData("Steady window", n == 0 ? "(waiting: on, stopper closed, 1.5 s after change)"
                        : String.format(java.util.Locale.US, "mean %.0f  min %.0f  max %.0f  (n=%d)", sum / n, min, max, n));
                telemetry.addData("Launch dips detected", fly.launches());
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
        } finally {
            if (hw != null) hw.stopAll();
            rt.close("ended");
        }
    }

    private static void log(FrostyRuntime rt, String what, double value, long now) {
        rt.log.emit(LogEvent.of("calib_input", now).put("what", what).put("value", value));
    }
}
