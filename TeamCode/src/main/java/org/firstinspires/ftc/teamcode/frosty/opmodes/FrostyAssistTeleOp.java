package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FieldPositions;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.frosty.FrostyFactory;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter.Actuator;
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
import org.firstinspires.ftc.teamcode.frosty.shooting.FlywheelMonitor;
import org.firstinspires.ftc.teamcode.frosty.shooting.ShootingAssist;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveObservation;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveStateEstimator;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.Alliance;
import org.firstinspires.ftc.teamcode.frosty.vision.HiveTagLayout.CellSide;
import org.firstinspires.ftc.teamcode.frosty.vision.PipelineScheduler;
import org.firstinspires.ftc.teamcode.frosty.vision.VisionFrame;

import java.util.List;

/**
 * Frosty Assist TeleOp: qual1main TeleOp's controls, unchanged, PLUS (when enabled and calibrated):
 * <ul>
 *   <li>LEFT TRIGGER (hold): HIVE-aware shooting assist (Project 1). It turns the robot onto
 *       the target and opens the stopper only when every readiness condition holds. The
 *       driver keeps forward/strafe. Release, or move the right stick, to take over at once.</li>
 *   <li>Y: request a camera relocalization (Project 3), applied only once the robot is still.</li>
 * </ul>
 * While a feature is blocked (all are, as of 2026-11-28), its button does nothing and the
 * Driver Station shows why. Everything else behaves exactly like "qual1main TeleOp", which stays
 * on the robot unchanged as the fallback: to go back, just select qual1main TeleOp.
 * <p>
 * Pose: Pedro's PinpointLocalizer on its own (no path follower), so driving does not depend on
 * Pedro's drivetrain tuning. Pinpoint offsets come from pedro/Constants (currently 0: see
 * Features.PEDRO_CONSTANTS_FILLED).
 */
public abstract class FrostyAssistTeleOp extends LinearOpMode {

    static final String ASSIST = "shooting_assist";
    private static final long TELEMETRY_PERIOD_NANOS = 100_000_000L;   // 10 Hz (DECODE lesson)
    private static final double TRIGGER_PRESSED = 0.5;

    protected abstract boolean isRed();

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        FrostyRuntime rt = new FrostyRuntime(getClass().getSimpleName());
        FrostyHardware hw = null;
        LimelightSource cam = null;
        ShootingAssist assist = null;
        try {
            hw = new FrostyHardware(hardwareMap, rt.arbiter, rt.log);
            rt.arbiter.claimAll(ActuatorArbiter.DRIVER, Actuator.values());
            long now = rt.clock.nowNanos();

            // Odometry is optional here: if the Pinpoint is missing or fails, keep driving exactly
            // like qual1main (which never uses it) and simply run without a pose.
            Pose start = PoseStorage.currentPose != null ? PoseStorage.currentPose : FieldPositions.start(isRed());
            PinpointLocalizer odo = null;
            try {
                odo = new PinpointLocalizer(hardwareMap, org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
                odo.setPose(start);
            } catch (RuntimeException e) {
                odo = null;
                rt.log.emit(LogEvent.of("fault", now).put("component", "odometry").put("why", "init: " + e));
            }
            final PinpointLocalizer odoFinal = odo;
            rt.log.emit(LogEvent.of("start_pose", now).put("x", start.x()).put("y", start.y())
                    .put("h_deg", Math.toDegrees(start.heading()))
                    .put("source", PoseStorage.currentPose != null ? "PoseStorage" : "FieldPositions placeholder"));

            PipelineScheduler sched = new PipelineScheduler(FrostyConfig.Vision.PIPELINE_TAGS, now,
                    FrostyConfig.Vision.PIPELINE_SETTLE.nanos());
            sched.claim("teleop");
            cam = LimelightSource.tryCreate(hardwareMap, sched, rt.log);
            boolean hasCam = cam != null;

            TagFieldMap map = TagFieldMap.unmeasured();
            List<String> shootBlockers = FrostyFactory.shootAssistBlockers(hasCam);
            List<String> locBlockers = FrostyFactory.correctionBlockers(hasCam, map);
            FrostyFactory.logBlockers(rt.log, "shoot_assist", shootBlockers, now);
            FrostyFactory.logBlockers(rt.log, "pose_correction", locBlockers, now);
            boolean assistEnabled = shootBlockers.isEmpty();

            final HiveStateEstimator redHive = FrostyFactory.hiveEstimator(Alliance.RED, rt.log);
            final HiveStateEstimator blueHive = FrostyFactory.hiveEstimator(Alliance.BLUE, rt.log);
            LocalizationManager loc = FrostyFactory.localization(LocalizationManager.Mode.CORRECT, locBlockers,
                    FrostyFactory.poseHistory(), new LocalizationManager.PoseIO() {
                        @Override
                        public void setPose(Pose2d p) {
                            if (odoFinal != null) PedroAdapters.localizerPoseIO(odoFinal).setPose(p);
                        }
                    }, rt.log);
            TagPoseSolver solver = FrostyFactory.tagSolver(map);
            FlywheelMonitor fly = FrostyFactory.flywheelMonitor(rt.log);
            assist = FrostyFactory.shootingAssist(rt.log, "teleop", now);
            Qual1mainControls controls = new Qual1mainControls();

            telemetry.addData("Build", FrostyRuntime.BUILD + " / " + FrostyConfig.CONFIG_VERSION);
            telemetry.addData("Camera", hasCam ? "Limelight found" : "NONE (vision features off)");
            telemetry.addData("Assist (LT)", assistEnabled ? "ENABLED" : "OFF - " + shootBlockers.size() + " blockers, first: " + shootBlockers.get(0));
            telemetry.addData("Localization", loc.mode() + (locBlockers.isEmpty() ? "" : " (correction blocked)"));
            telemetry.addData("Log", rt.telemetryLine());
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;

            boolean wasEngaged = false, prevY = false;
            long lastTelemetry = Long.MIN_VALUE;
            CellSide[] restRed = {null}, restBlue = {null};
            while (opModeIsActive()) {
                now = rt.clock.nowNanos();
                rt.loopTick(now);
                hw.clearBulkCache();
                Pose2d pose = null;
                if (odo != null) {
                    try {
                        odo.update();
                        pose = PedroAdapters.fromPedro(odo.pose());
                        loc.recordOdometry(now, pose);
                    } catch (RuntimeException e) {
                        rt.log.emit(LogEvent.of("fault", now).put("component", "odometry").put("why", "update: " + e));
                        odo = null;   // stop using it; driving continues
                    }
                }

                // ---- vision (shared by Projects 1 and 3)
                VisionFrame frame = hasCam ? cam.read(now) : VisionFrame.none("no_camera", now, 0);
                HiveObservation red = redHive.update(frame, loc.turnRateDegPerS(), now);
                HiveObservation blue = blueHive.update(frame, loc.turnRateDegPerS(), now);
                HiveObservation ours = isRed() ? red : blue;
                restRed[0] = red.restingUpSide();
                restBlue[0] = blue.restingUpSide();
                if (frame.valid && !frame.tags.isEmpty()) {
                    final CellSide r = restRed[0], b = restBlue[0];
                    Pose2d atCapture = loc.poseAt(frame.captureNanos);
                    TagPoseSolver.Result res = solver.solve(frame, new TagPoseSolver.HiveRestState() {
                        @Override
                        public CellSide upSide(Alliance hive) { return hive == Alliance.RED ? r : b; }
                    }, atCapture == null ? Double.NaN : atCapture.heading);
                    if (res.measurement != null) loc.onMeasurement(res.measurement, now);
                    else loc.onNoMeasurement(res.reason, frame.captureNanos, now);
                }

                // ---- flywheel + driver + assist
                fly.update(now, hw.flywheelVelocity());
                controls.update(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_bumper, gamepad1.left_bumper, gamepad1.b, gamepad1.x);
                Pose2d atCap = ours.targetValid ? loc.poseAt(ours.captureNanos) : null;
                double aim = atCap == null || pose == null ? Double.NaN : ours.aimErrorNowDeg(pose.heading, atCap.heading);
                boolean hiveObserved = hasCam && FrostyConfig.Features.HIVE_VISION;
                ShootingAssist.Output out = assist.update(new ShootingAssist.Inputs(
                        assistEnabled && gamepad1.left_trigger > TRIGGER_PRESSED, gamepad1.right_stick_x,
                        ours.targetValid && !Double.isNaN(aim), aim, hiveObserved, ours.state,
                        fly.calibrated(), fly.ready()), now);
                wasEngaged = handOver(rt.arbiter, out.engaged, wasEngaged);

                // ---- commands (each one checked against the owner)
                hw.setTranslation(ActuatorArbiter.DRIVER, controls.forward, controls.left);
                if (out.engaged) {
                    hw.setRotation(ASSIST, Double.isNaN(out.turnPower) ? 0 : out.turnPower);
                    hw.setStopperOpen(ASSIST, out.stopperOpen);
                    hw.setIntake(ASSIST, out.feedIntake ? FrostyHardware.IntakeMode.COLLECT : controls.intake);
                } else {
                    hw.setRotation(ActuatorArbiter.DRIVER, controls.ccw);
                    hw.setStopperOpen(ActuatorArbiter.DRIVER, controls.stopperOpen);
                    hw.setIntake(ActuatorArbiter.DRIVER, controls.intake);
                }
                hw.setFlywheelPower(ActuatorArbiter.DRIVER, FrostyConfig.Flywheel.POWER.value);
                hw.applyDrive();
                fly.setFeedOpen(hw.stopperOpen(), now);

                if (gamepad1.y && !prevY) loc.requestRelocalize(now);
                prevY = gamepad1.y;

                if (lastTelemetry == Long.MIN_VALUE || now - lastTelemetry >= TELEMETRY_PERIOD_NANOS) {
                    lastTelemetry = now;
                    showTelemetry(rt, assistEnabled, shootBlockers, out, ours, fly, loc, pose, controls);
                }
            }
        } finally {
            if (assist != null) assist.cancel("opmode_stop", rt.clock.nowNanos());
            if (hw != null) hw.stopAll();
            if (cam != null) cam.stop();
            rt.close(isStopRequested() ? "stop_requested" : "ended");
        }
    }

    /** Ownership of rotation, stopper and intake moves between driver and assist in one place. */
    static boolean handOver(ActuatorArbiter arb, boolean engaged, boolean wasEngaged) {
        if (engaged && !wasEngaged) {
            for (Actuator a : new Actuator[]{Actuator.DRIVE_ROTATION, Actuator.STOPPER, Actuator.INTAKE})
                arb.release(a, ActuatorArbiter.DRIVER);
            arb.claimAll(ASSIST, Actuator.DRIVE_ROTATION, Actuator.STOPPER, Actuator.INTAKE);
        } else if (!engaged && wasEngaged) {
            arb.releaseAll(ASSIST);
            arb.claimAll(ActuatorArbiter.DRIVER, Actuator.DRIVE_ROTATION, Actuator.STOPPER, Actuator.INTAKE);
        }
        return engaged;
    }

    private void showTelemetry(FrostyRuntime rt, boolean assistEnabled, List<String> blockers,
                               ShootingAssist.Output out, HiveObservation hive, FlywheelMonitor fly,
                               LocalizationManager loc, Pose2d pose, Qual1mainControls c) {
        telemetry.addData("Assist", assistEnabled ? out.state + " " + out.inhibits : "OFF: " + blockers.get(0));
        telemetry.addData("HIVE", "%s (%s)", hive.state, hive.evidence);
        telemetry.addData("Flywheel", "%.0f t/s %s", fly.speed(),
                fly.calibrated() ? (fly.ready() ? "READY" : "not ready") : "ready speed NOT MEASURED");
        telemetry.addData("Pose", "%s  loc %s acc %d rej %d", pose, loc.mode(), loc.acceptedCount(), loc.rejectedCount());
        telemetry.addData("Mode", c.precise() ? "precise" : "normal");
        telemetry.addData("Intake toggle", c.intakeToggleOn() ? "ON" : "off");
        telemetry.addData("Log", rt.telemetryLine());
        telemetry.update();
    }
}
