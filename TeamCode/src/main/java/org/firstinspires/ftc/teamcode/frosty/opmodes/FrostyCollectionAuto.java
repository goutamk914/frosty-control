package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FieldPositions;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.frosty.FrostyFactory;
import org.firstinspires.ftc.teamcode.frosty.collection.AcquisitionConfirmer;
import org.firstinspires.ftc.teamcode.frosty.collection.BallProjector;
import org.firstinspires.ftc.teamcode.frosty.collection.BallTracker;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionController;
import org.firstinspires.ftc.teamcode.frosty.collection.CollectionGeometry;
import org.firstinspires.ftc.teamcode.frosty.collection.TargetSelector;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter.Actuator;
import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyHardware;
import org.firstinspires.ftc.teamcode.frosty.hw.FrostyRuntime;
import org.firstinspires.ftc.teamcode.frosty.hw.LimelightSource;
import org.firstinspires.ftc.teamcode.frosty.hw.PedroAdapters;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.TagFieldMap;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

import java.util.List;

/**
 * Project 2: adaptive collection. Choose during INIT:
 * <ul>
 *   <li>dpad left/right — alliance</li>
 *   <li>dpad up/down — TRACK_ONLY (robot does NOT move: detection, tracking and selection are
 *       logged for evaluation recordings) or RUN (needs every blocker cleared).</li>
 * </ul>
 * RUN drives with Pedro's follower (paths) and our vision servo (final approach). The intake
 * is commanded by the controller. With no intake sensor on Frosty, RUN is UNVERIFIED mode:
 * attempts are logged, pickups are never claimed.
 * <p>
 * Motor directions: FrostyHardware is created BEFORE Pedro's follower, so the follower's
 * Mecanum config (pedro/Constants) sets the drive motors last; FrostyHardware never commands
 * the drive here (the drive actuators are owned by "pedro").
 */
@Autonomous(name = "Frosty Adaptive Collection", group = "Frosty")
public class FrostyCollectionAuto extends LinearOpMode {

    private static final String OWNER = "collection";
    private static final long SELECT_LOG_PERIOD_NANOS = 250_000_000L;

    @Override
    public void runOpMode() {
        FrostyRuntime rt = new FrostyRuntime("FrostyCollectionAuto");
        FrostyHardware hw = null;
        LimelightSource cam = null;
        Follower follower = null;
        CollectionController controller = null;
        Pose2d pose = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(OWNER, Actuator.INTAKE, Actuator.STOPPER, Actuator.FLYWHEEL);
            rt.arbiter.claimAll("pedro", Actuator.DRIVE_TRANSLATION, Actuator.DRIVE_ROTATION);
            long now = rt.clock.nowNanos();
            PipelineScheduler sched = new PipelineScheduler(FrostyConfig.Vision.PIPELINE_BALLS, now,
                    FrostyConfig.Vision.PIPELINE_SETTLE.nanos());
            sched.claim(OWNER);
            cam = LimelightSource.tryCreate(hardwareMap, sched, rt.log);
            List<String> blockers = FrostyFactory.collectionBlockers(cam != null);
            FrostyFactory.logBlockers(rt.log, "adaptive_collection", blockers, now);

            boolean isRed = false, run = false, pl = false, pr = false, pu = false, pd = false;
            while (opModeInInit()) {
                if ((gamepad1.dpad_left && !pl) || (gamepad1.dpad_right && !pr)) isRed = !isRed;
                if ((gamepad1.dpad_up && !pu) || (gamepad1.dpad_down && !pd)) run = !run;
                pl = gamepad1.dpad_left; pr = gamepad1.dpad_right; pu = gamepad1.dpad_up; pd = gamepad1.dpad_down;
                telemetry.addData("Alliance (dpad L/R)", isRed ? "RED" : "BLUE");
                telemetry.addData("Mode (dpad U/D)", run ? (blockers.isEmpty() ? "RUN" : "RUN BLOCKED -> TRACK_ONLY") : "TRACK_ONLY (no motion)");
                telemetry.addData("Blockers", blockers.size() + (blockers.isEmpty() ? "" : " first: " + blockers.get(0)));
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
            if (isStopRequested()) return;
            boolean moving = run && blockers.isEmpty();
            rt.log.emit(LogEvent.of("collect_config", rt.clock.nowNanos()).put("alliance", isRed ? "RED" : "BLUE")
                    .put("requested", run ? "RUN" : "TRACK_ONLY").put("effective", moving ? "RUN" : "TRACK_ONLY"));

            Pose start = PoseStorage.currentPose != null ? PoseStorage.currentPose : FieldPositions.start(isRed);
            PinpointLocalizer odo = null;
            LocalizationManager.PoseIO io;
            if (moving) {
                follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
                follower.setPose(start);
                io = PedroAdapters.followerPoseIO(follower);
            } else {
                odo = new PinpointLocalizer(hardwareMap, org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
                odo.setPose(start);
                io = PedroAdapters.localizerPoseIO(odo);
            }
            LocalizationManager loc = FrostyFactory.localization(LocalizationManager.Mode.LOG_ONLY,
                    FrostyFactory.correctionBlockers(cam != null, TagFieldMap.unmeasured()),
                    FrostyFactory.poseHistory(), io, rt.log);
            BallProjector proj = FrostyFactory.ballProjector();
            BallTracker tracker = FrostyFactory.ballTracker(rt.log);
            CollectionGeometry geom = FrostyFactory.collectionGeometry(isRed);
            TargetSelector selector = FrostyFactory.targetSelector(geom);
            if (moving) {
                controller = new CollectionController(tracker, selector, geom,
                        new AcquisitionConfirmer(FrostyConfig.Collect.ACQ_DEBOUNCE.value,
                                FrostyConfig.Collect.ACQ_HOLD.value, AcquisitionConfirmer.NONE),
                        PedroAdapters.navigation(follower), FrostyConfig.Collect.limits(), rt.log);
                loc.addListener(controller);
                controller.start(rt.clock.nowNanos());
            }

            org.firstinspires.ftc.teamcode.frosty.core.PoseWatchdog watchdog =
                    new org.firstinspires.ftc.teamcode.frosty.core.PoseWatchdog(FrostyConfig.Collect.POSE_STALE.nanos());
            int current = -1;
            long lastSelectLog = Long.MIN_VALUE;
            while (opModeIsActive()) {
                now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                if (odo != null) odo.update();
                pose = PedroAdapters.fromPedro(follower != null ? follower.pose() : odo.pose());
                loc.recordOdometry(now, pose);
                watchdog.update(now, pose);
                VisionFrame f = cam != null ? cam.read(now) : VisionFrame.none("no_camera", now, 0);
                if (f.valid) tracker.ingest(f, loc.poseAt(f.captureNanos), proj, FrostyFactory.RADIUS, now);

                String status;
                if (controller != null) {
                    CollectionController.State cs = controller.state();
                    boolean driving = cs == CollectionController.State.APPROACH || cs == CollectionController.State.FINAL
                            || cs == CollectionController.State.COLLECT;
                    CollectionController.Output out = controller.update(now, pose, watchdog.fresh(now, pose, driving));
                    hw.setIntake(OWNER, out.intakeOn ? FrostyHardware.IntakeMode.COLLECT : FrostyHardware.IntakeMode.OFF);
                    status = out.state + " (" + controller.mode() + ") attempts " + controller.unverifiedAttempts()
                            + " confirmed " + controller.confirmedPickups();
                } else {
                    tracker.expire(now);
                    if (now - lastSelectLog >= SELECT_LOG_PERIOD_NANOS) {
                        lastSelectLog = now;
                        TargetSelector.Selection s = selector.select(pose, tracker, current, now);
                        current = s.trackId;
                        rt.log.emit(LogEvent.of("collect_select", now).put("track", s.trackId).put("decision", s.decision)
                                .put("candidates", s.considered.size()).put("tracking_only", true)
                                .put("cost_s", s.chosen == null ? Double.NaN : s.chosen.cost));
                    }
                    status = "TRACK_ONLY tracks " + tracker.tracks().size() + " selected " + current;
                }
                if (follower != null) follower.update();

                telemetry.addData("Collection", status);
                telemetry.addData("Pose", pose.toString());
                telemetry.addData("Frame", f.valid ? "balls " + f.balls.size() : "none: " + f.invalidReason);
                telemetry.addData("Log", rt.telemetryLine());
                telemetry.update();
            }
        } finally {
            if (controller != null) controller.cancel("opmode_stop");
            if (follower != null) follower.stop();
            if (hw != null) hw.stopAll();
            if (cam != null) cam.stop();
            if (pose != null && pose.isFinite()) PoseStorage.currentPose = PedroAdapters.toPedro(pose);
            rt.close("ended");
        }
    }
}
