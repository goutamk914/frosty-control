package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter.Actuator;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyRuntime;
import org.firstinspires.ftc.teamcode.frosty.hw.PedroAdapters;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;

/**
 * Project 2 BASELINE for comparison: a fixed routine that drives a pre-written route through
 * where the balls of the test layout are expected, intake running, no vision. Same logging and
 * the same time budget as the adaptive mode so the two can be compared on the SAME layouts.
 * <p>
 * ROUTE is a TEST FIXTURE for one measured layout (docs/frosty/PROJECT2.md "Layout A"), BLUE
 * side, FIELD inches. Placeholder until Layout A is measured on the practice field. Red is
 * mirrored (x -> 144 - x, heading -> 180 - heading).
 */
@Autonomous(name = "Frosty Fixed Collect (baseline)", group = "Frosty")
public class FrostyFixedCollectBaseline extends LinearOpMode {

    private static final String OWNER = "baseline";

    /** {x, y, headingDeg}; first entry is the start pose. PLACEHOLDER — measure Layout A. */
    static final double[][] ROUTE_BLUE = {
            {56, 8, 90},
            {40, 30, 180},
            {24, 30, 180},
            {24, 48, 90},
    };

    @Override
    public void runOpMode() {
        FrostyRuntime rt = new FrostyRuntime("FrostyFixedCollectBaseline");
        FrostyHardware hw = null;
        Follower follower = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(OWNER, Actuator.INTAKE, Actuator.STOPPER, Actuator.FLYWHEEL);
            rt.arbiter.claimAll("pedro", Actuator.DRIVE_TRANSLATION, Actuator.DRIVE_ROTATION);
            java.util.List<String> blockers = org.firstinspires.ftc.teamcode.frosty.FrostyFactory.baselineBlockers();
            org.firstinspires.ftc.teamcode.frosty.FrostyFactory.logBlockers(rt.log, "baseline", blockers, rt.clock.nowNanos());
            boolean blocked = !blockers.isEmpty();
            boolean isRed = false, pl = false, pr = false;
            while (opModeInInit()) {
                if ((gamepad1.dpad_left && !pl) || (gamepad1.dpad_right && !pr)) isRed = !isRed;
                pl = gamepad1.dpad_left; pr = gamepad1.dpad_right;
                telemetry.addData("Alliance (dpad L/R)", isRed ? "RED" : "BLUE");
                telemetry.addData("Status", blocked ? "BLOCKED - will not move: " + blockers.get(0) : "ready");
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
            if (isStopRequested()) return;
            if (blocked) {
                while (opModeIsActive()) idle();
                return;
            }
            Pose2d[] route = new Pose2d[ROUTE_BLUE.length];
            for (int i = 0; i < route.length; i++) {
                double x = isRed ? 144 - ROUTE_BLUE[i][0] : ROUTE_BLUE[i][0];
                double h = isRed ? 180 - ROUTE_BLUE[i][2] : ROUTE_BLUE[i][2];
                route[i] = new Pose2d(x, ROUTE_BLUE[i][1], Math.toRadians(h));
            }
            follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
            follower.setPose(PedroAdapters.toPedro(route[0]));
            long start = rt.clock.nowNanos();
            long budget = (long) (FrostyConfig.Collect.TIME_BUDGET.value * MonoClock.NANOS_PER_MS);
            long legTimeout = (long) (FrostyConfig.Collect.PATH_TIMEOUT.value * MonoClock.NANOS_PER_MS);
            int leg = 0;
            long legStart = start;
            boolean started = false;
            while (opModeIsActive()) {
                long now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                hw.setIntake(OWNER, FrostyHardware.IntakeMode.COLLECT);
                if (now - start > budget) {
                    rt.log.emit(LogEvent.of("baseline_end", now).put("reason", "time_budget").put("leg", leg));
                    break;
                }
                if (!started || (!follower.following() && leg < route.length - 1) || now - legStart > legTimeout) {
                    if (started) rt.log.emit(LogEvent.of("baseline_leg", now).put("leg", leg).put("event", "end")
                            .put("timeout", now - legStart > legTimeout));
                    if (started) leg++;
                    if (leg >= route.length - 1) {
                        rt.log.emit(LogEvent.of("baseline_end", now).put("reason", "route_complete"));
                        break;
                    }
                    follower.follow(com.pedropathing.api.Paths.line(PedroAdapters.toPedro(route[leg]),
                            PedroAdapters.toPedro(route[leg + 1])).linear(PedroAdapters.toPedro(route[leg]),
                            PedroAdapters.toPedro(route[leg + 1])));
                    rt.log.emit(LogEvent.of("baseline_leg", now).put("leg", leg).put("event", "start")
                            .put("to_x", route[leg + 1].x).put("to_y", route[leg + 1].y));
                    legStart = now;
                    started = true;
                }
                follower.update();
                telemetry.addData("Leg", leg);
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
        } finally {
            if (follower != null) follower.stop();
            if (hw != null) hw.stopAll();
            rt.close("ended");
        }
    }
}
