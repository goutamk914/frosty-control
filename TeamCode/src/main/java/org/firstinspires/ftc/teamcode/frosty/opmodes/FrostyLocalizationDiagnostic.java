package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.frosty.FrostyFactory;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyRuntime;
import org.firstinspires.ftc.teamcode.frosty.hw.LimelightSource;
import org.firstinspires.ftc.teamcode.frosty.hw.PedroAdapters;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.TagFieldMap;
import org.firstinspires.ftc.teamcode.frosty.localization.TagPoseSolver;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveStateEstimator;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

import java.util.List;

/**
 * Project 3 diagnostic. Choose a mode during INIT with dpad left/right:
 * <ul>
 *   <li>ODOMETRY_ONLY — odometry logged; camera measurements logged but not evaluated.</li>
 *   <li>LOG_ONLY — every measurement evaluated and logged with the correction it WOULD apply.</li>
 *   <li>CORRECT — corrections applied (only if no blockers; otherwise runs as LOG_ONLY and
 *       says so).</li>
 * </ul>
 * Replay of recorded observations is done offline with ReplayCli (docs/frosty/PROJECT3.md).
 * <pre>
 *   Driving: qual1main controls (mechanisms stay off)
 *   A  operator mark: "robot placed at reference point N" (N counts up) — for error vs truth
 *   B  operator mark: "reference point N measured value entered on sheet"
 *   Y  request relocalization (applied only while still)
 * </pre>
 * Starting pose = (0,0,0) unless a reference start pose is entered on the results sheet; what
 * matters for validation is the pose at each marked reference point, compared with the
 * tape-measured truth on the sheet. The fused estimate is never used as its own truth.
 */
@TeleOp(name = "Frosty Localization Diagnostic", group = "Frosty Diagnostics")
public class FrostyLocalizationDiagnostic extends LinearOpMode {

    @Override
    public void runOpMode() {
        FrostyRuntime rt = new FrostyRuntime("FrostyLocalizationDiagnostic");
        FrostyHardware hw = null;
        LimelightSource cam = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(ActuatorArbiter.DRIVER, ActuatorArbiter.Actuator.values());
            PinpointLocalizer odo = new PinpointLocalizer(hardwareMap, org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
            odo.setPose(new Pose(0, 0, 0));
            long now = rt.clock.nowNanos();
            PipelineScheduler sched = new PipelineScheduler(FrostyConfig.Vision.PIPELINE_TAGS, now,
                    FrostyConfig.Vision.PIPELINE_SETTLE.nanos());
            sched.claim("loc_diag");
            cam = LimelightSource.tryCreate(hardwareMap, sched, rt.log);
            TagFieldMap map = TagFieldMap.unmeasured();
            List<String> blockers = FrostyFactory.correctionBlockers(cam != null, map);
            FrostyFactory.logBlockers(rt.log, "pose_correction", blockers, now);

            LocalizationManager.Mode[] modes = LocalizationManager.Mode.values();
            int sel = 1;
            boolean pl = false, pr = false;
            while (opModeInInit()) {
                if (gamepad1.dpad_left && !pl) sel = (sel + modes.length - 1) % modes.length;
                if (gamepad1.dpad_right && !pr) sel = (sel + 1) % modes.length;
                pl = gamepad1.dpad_left;
                pr = gamepad1.dpad_right;
                LocalizationManager.Mode eff = LocalizationManager.effectiveMode(modes[sel], blockers);
                telemetry.addData("Mode (dpad L/R)", modes[sel] + (eff != modes[sel] ? " -> runs as " + eff : ""));
                telemetry.addData("Camera", cam != null ? "found" : "NONE");
                telemetry.addData("Blockers", blockers.size() + (blockers.isEmpty() ? "" : " first: " + blockers.get(0)));
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
            if (isStopRequested()) return;

            LocalizationManager loc = FrostyFactory.localization(modes[sel], blockers, FrostyFactory.poseHistory(),
                    PedroAdapters.localizerPoseIO(odo), rt.log);
            rt.log.emit(LogEvent.of("diag_mode", rt.clock.nowNanos()).put("requested", modes[sel].name())
                    .put("effective", loc.mode().name()));
            HiveStateEstimator red = FrostyFactory.hiveEstimator(Alliance.RED, rt.log);
            HiveStateEstimator blue = FrostyFactory.hiveEstimator(Alliance.BLUE, rt.log);
            TagPoseSolver solver = FrostyFactory.tagSolver(map);
            Qual1mainControls controls = new Qual1mainControls();
            int refPoint = 0;
            boolean pA = false, pB = false, pY = false;
            while (opModeIsActive()) {
                now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                odo.update();
                Pose2d pose = PedroAdapters.fromPedro(odo.pose());
                loc.recordOdometry(now, pose);
                VisionFrame f = cam != null ? cam.read(now) : VisionFrame.none("no_camera", now, 0);
                HiveObservation r = red.update(f, loc.turnRateDegPerS(), now);
                HiveObservation b = blue.update(f, loc.turnRateDegPerS(), now);
                if (f.valid && !f.tags.isEmpty()) {
                    final CellSide ru = r.restingUpSide(), bu = b.restingUpSide();
                    Pose2d atCap = loc.poseAt(f.captureNanos);
                    TagPoseSolver.Result res = solver.solve(f, new TagPoseSolver.HiveRestState() {
                        @Override
                        public CellSide upSide(Alliance h) { return h == Alliance.RED ? ru : bu; }
                    }, atCap == null ? Double.NaN : atCap.heading);
                    if (res.measurement != null) loc.onMeasurement(res.measurement, now);
                    else loc.onNoMeasurement(res.reason, f.captureNanos, now);
                }
                controls.update(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        false, false, false, gamepad1.x);
                hw.setTranslation(ActuatorArbiter.DRIVER, controls.forward, controls.left);
                hw.setRotation(ActuatorArbiter.DRIVER, controls.ccw);
                hw.applyDrive();
                if (gamepad1.a && !pA) rt.mark("ref_point " + (++refPoint) + " placed; pose " + pose, now);
                if (gamepad1.b && !pB) rt.mark("ref_point " + refPoint + " truth recorded on sheet", now);
                if (gamepad1.y && !pY) loc.requestRelocalize(now);
                pA = gamepad1.a; pB = gamepad1.b; pY = gamepad1.y;

                telemetry.addData("Mode", loc.mode());
                telemetry.addData("Pose", pose.toString());
                telemetry.addData("Speed", "%.1f in/s, turn %.0f deg/s", loc.speedInPerS(), loc.turnRateDegPerS());
                telemetry.addData("Measurements", "accepted %d rejected %d last %s", loc.acceptedCount(),
                        loc.rejectedCount(), loc.lastDecision() == null ? "-" : loc.lastDecision().reason);
                telemetry.addData("HIVE red/blue", "%s / %s", r.state, b.state);
                telemetry.addData("Reference point", refPoint);
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
        } finally {
            if (hw != null) hw.stopAll();
            if (cam != null) cam.stop();
            rt.close("ended");
        }
    }
}
