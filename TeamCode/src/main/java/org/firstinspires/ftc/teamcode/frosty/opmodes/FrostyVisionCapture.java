package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.frosty.FrostyFactory;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyRuntime;
import org.firstinspires.ftc.teamcode.frosty.hw.LimelightSource;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveStateEstimator;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

/**
 * Feasibility + evidence capture for Projects 1–3 (needs a Limelight mounted in its final
 * position). Logs every camera frame (tags, balls, latencies) and saves Limelight snapshots on
 * request, so the team can check — on REAL images from Frosty's mount — whether the HIVE CELL
 * clusters are visible, whether a tip can be seen, and how detections project.
 * <pre>
 *   dpad up / down   AprilTag pipeline / ball pipeline
 *   A                save a Limelight snapshot + log a mark (name = runId_N)
 *   X / Y            operator marks: "HIVE tipped now" / "HIVE at rest now" (ground truth for P1)
 *   B                operator mark: "occlusion started/ended"
 *   Driving          qual1main controls (mechanisms stay off)
 * </pre>
 * Snapshots are stored ON THE LIMELIGHT; download them from its web UI (docs/frosty/PROJECT1.md).
 */
@TeleOp(name = "Frosty Vision Capture", group = "Frosty Diagnostics")
public class FrostyVisionCapture extends LinearOpMode {

    @Override
    public void runOpMode() {
        FrostyRuntime rt = new FrostyRuntime("FrostyVisionCapture");
        FrostyHardware hw = null;
        LimelightSource cam = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(ActuatorArbiter.DRIVER, ActuatorArbiter.Actuator.values());
            long now = rt.clock.nowNanos();
            PipelineScheduler sched = new PipelineScheduler(FrostyConfig.Vision.PIPELINE_TAGS, now,
                    FrostyConfig.Vision.PIPELINE_SETTLE.nanos());
            sched.claim("capture");
            cam = LimelightSource.tryCreate(hardwareMap, sched, rt.log);
            telemetry.addData("Camera", cam == null ? "NONE - mount a Limelight named 'limelight' first" : "found");
            telemetry.addData("Log", rt.telemetryLine());
            telemetry.update();
            waitForStart();

            HiveStateEstimator red = FrostyFactory.hiveEstimator(Alliance.RED, rt.log);
            HiveStateEstimator blue = FrostyFactory.hiveEstimator(Alliance.BLUE, rt.log);
            Qual1mainControls controls = new Qual1mainControls();
            int snaps = 0;
            boolean pA = false, pX = false, pY = false, pB = false;
            VisionFrame last = null;
            while (opModeIsActive()) {
                now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                if (gamepad1.dpad_up) sched.request("capture", FrostyConfig.Vision.PIPELINE_TAGS, now);
                if (gamepad1.dpad_down) sched.request("capture", FrostyConfig.Vision.PIPELINE_BALLS, now);
                VisionFrame f = cam != null ? cam.read(now) : VisionFrame.none("no_camera", now, 0);
                if (f.valid && !f.sameResultAs(last)) logFrame(rt, f, now);
                if (f.valid) last = f;
                // HIVE estimators only see tag-pipeline frames (a ball frame has no tags by design).
                VisionFrame tagFrame = sched.active() == FrostyConfig.Vision.PIPELINE_TAGS ? f
                        : VisionFrame.none("ball_pipeline_active", now, sched.generation());
                HiveObservation r = red.update(tagFrame, 0, now);
                HiveObservation b = blue.update(tagFrame, 0, now);

                if (gamepad1.a && !pA && cam != null) {
                    String name = rt.runId + "_" + (++snaps);
                    boolean ok = cam.snapshot(name);
                    rt.log.emit(LogEvent.of("snapshot", now).put("name", name).put("ok", ok)
                            .put("pipeline", sched.active()).put("last_stamp", last == null ? Double.NaN : last.sourceStamp));
                }
                if (gamepad1.x && !pX) rt.mark("HIVE tipped now (operator)", now);
                if (gamepad1.y && !pY) rt.mark("HIVE at rest now (operator)", now);
                if (gamepad1.b && !pB) rt.mark("occlusion toggle (operator)", now);
                pA = gamepad1.a; pX = gamepad1.x; pY = gamepad1.y; pB = gamepad1.b;

                controls.update(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        false, false, false, false);
                hw.setTranslation(ActuatorArbiter.DRIVER, controls.forward, controls.left);
                hw.setRotation(ActuatorArbiter.DRIVER, controls.ccw);
                hw.applyDrive();

                telemetry.addData("Pipeline", sched.active() == FrostyConfig.Vision.PIPELINE_TAGS ? "TAGS" : "BALLS");
                telemetry.addData("Frame", f.valid ? String.format(java.util.Locale.US, "tags %d balls %d age %.0f ms",
                        f.tags.size(), f.balls.size(), f.ageMs(now)) : "none: " + f.invalidReason);
                telemetry.addData("HIVE red", "%s (%s)", r.state, r.evidence);
                telemetry.addData("HIVE blue", "%s (%s)", b.state, b.evidence);
                telemetry.addData("Snapshots", snaps);
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
        } finally {
            if (hw != null) hw.stopAll();
            if (cam != null) cam.stop();
            rt.close("ended");
        }
    }

    private static void logFrame(FrostyRuntime rt, VisionFrame f, long now) {
        StringBuilder ids = new StringBuilder("[");
        StringBuilder txs = new StringBuilder("[");
        StringBuilder tys = new StringBuilder("[");
        for (int i = 0; i < f.tags.size(); i++) {
            if (i > 0) { ids.append(','); txs.append(','); tys.append(','); }
            ids.append(f.tags.get(i).id);
            txs.append(f.tags.get(i).txDeg);
            tys.append(f.tags.get(i).tyDeg);
        }
        rt.log.emit(LogEvent.of("vision_frame", now).put("pipeline", f.pipeline).put("gen", f.generation)
                .put("stamp", f.sourceStamp).put("capture_ns", f.captureNanos).put("staleness_ms", f.stalenessMs)
                .put("cap_lat_ms", f.captureLatencyMs).put("targ_lat_ms", f.targetingLatencyMs)
                .putRaw("tag_ids", ids.append(']').toString()).putRaw("tag_tx", txs.append(']').toString())
                .putRaw("tag_ty", tys.append(']').toString()).put("balls", f.balls.size()));
    }
}
