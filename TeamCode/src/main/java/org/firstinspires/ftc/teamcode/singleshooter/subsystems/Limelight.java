package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.singleshooter.FieldPositions;

import java.util.List;

/**
 * Limelight 3A vision for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * Same setup as DECODE: ONE Limelight ("limelight") does both jobs by switching
 * pipelines. It starts on the AprilTag pipeline (aiming + relocalizing);
 * {@link #useBallPipeline()} switches it to the ball detector and
 * {@link #useAprilTagPipeline()} switches it back. Only one pipeline runs at a time,
 * so tag reads ({@link #getTag}, {@link #localize}) return nothing while on balls,
 * and ball reads return nothing while on tags.
 *
 * USE:
 *   Limelight limelight = new Limelight(hardwareMap);
 *   ... every loop:  limelight.update();   // then read tags / balls
 *
 * PIPELINES (configure in the Limelight web UI, http://limelight.local:5801 over USB):
 *   pipeline 0 = AprilTag (fiducial) with the BioBuzz field map uploaded (for botpose)
 *   pipeline 1 = neural detector trained on BioBuzz balls
 * Tip from DECODE: the web UI did not connect reliably from a Mac — use a Windows laptop.
 */
public class Limelight {

    // ===== CONFIGURATION =====
    public static final String CAMERA_NAME = "limelight";

    public static final int PIPELINE_APRILTAG = 0;
    public static final int PIPELINE_BALL = 1;

    /** Results older than this are treated as "nothing seen" (camera lag / disconnect). */
    private static final long MAX_STALENESS_MS = 150;
    /** Ignore neural detections below this confidence (0..1). TODO(tune) */
    private static final double MIN_BALL_CONFIDENCE = 0.5;
    /**
     * Only chase detections whose class name is in this list; empty = any class.
     * Use it if the model is trained on several ball colors and only some are ours.
     */
    private static final String[] BALL_CLASSES = {};

    private static final double METERS_TO_INCHES = 39.3701;
    private static final double FIELD_HALF = 72.0;

    private final Limelight3A limelight;
    // Last pipeline we asked for, so useX() calls are cheap no-ops when already there
    // (pipelineSwitch has real latency on the camera).
    private int pipeline = PIPELINE_APRILTAG;
    private LLResult result;

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, CAMERA_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE_APRILTAG);
        limelight.start();
    }

    /** Fetch the newest frame. Call once per loop; every getter below reads this snapshot. */
    public void update() {
        LLResult latest = limelight.getLatestResult();
        if (latest == null || !latest.isValid() || latest.getStaleness() > MAX_STALENESS_MS
                // After a pipeline switch, frames from the old pipeline arrive for a bit.
                || latest.getPipelineIndex() != pipeline)
            result = null;
        else
            result = latest;
    }

    // ===== PIPELINE SWITCHING =====

    /** Switch to the AprilTag pipeline (for getTag()/localize()). Cheap no-op if already there. */
    public void useAprilTagPipeline() {
        setPipeline(PIPELINE_APRILTAG);
    }

    /** Switch to the ball neural-detector pipeline. Cheap no-op if already there. */
    public void useBallPipeline() {
        setPipeline(PIPELINE_BALL);
    }

    private void setPipeline(int newPipeline) {
        if (pipeline != newPipeline) {
            limelight.pipelineSwitch(newPipeline);
            pipeline = newPipeline;
            result = null;
        }
    }

    public int getCurrentPipeline() { return pipeline; }

    public boolean isConnected() { return limelight.isConnected(); }

    // ==================== APRILTAGS ====================

    /** Snapshot of one AprilTag this loop. Never null — check {@link #valid}. */
    public static final class TagTarget {
        public static final TagTarget NONE = new TagTarget(false, -1, 0, 0, 0);

        public final boolean valid;
        public final int id;
        /** Horizontal angle to the tag, degrees. Positive = tag is to the RIGHT. */
        public final double tx;
        /** Vertical angle to the tag, degrees. */
        public final double ty;
        /** Tag area, % of image — bigger = closer. */
        public final double area;

        TagTarget(boolean valid, int id, double tx, double ty, double area) {
            this.valid = valid;
            this.id = id;
            this.tx = tx;
            this.ty = ty;
            this.area = area;
        }
    }

    /**
     * The tag with this ID, or the largest (closest) visible tag when {@code id < 0}.
     * Returns {@link TagTarget#NONE} if it isn't in view.
     */
    public TagTarget getTag(int id) {
        if (result == null || pipeline != PIPELINE_APRILTAG)
            return TagTarget.NONE;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null)
            return TagTarget.NONE;
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult t : tags) {
            if (id >= 0 && t.getFiducialId() != id)
                continue;
            if (best == null || t.getTargetArea() > best.getTargetArea())
                best = t;
        }
        if (best == null)
            return TagTarget.NONE;
        return new TagTarget(true, best.getFiducialId(), best.getTargetXDegrees(),
                best.getTargetYDegrees(), best.getTargetArea());
    }

    /** Number of tags in view this loop. */
    public int getTagCount() {
        if (result == null || pipeline != PIPELINE_APRILTAG || result.getFiducialResults() == null)
            return 0;
        return result.getFiducialResults().size();
    }

    /** ID of the closest tag in view, or -1 if none. */
    public int getAprilTagID() {
        return getTag(-1).id;
    }

    /**
     * Alliance-guarded localization (as in DECODE): only accepts a fix while OUR goal's
     * AprilTag ({@link FieldPositions#goalTagId}) is in view, so a fix built from the
     * opponent's tag can't reset the pose. Falls back to any tag while the goal tag IDs
     * are still -1 (unknown).
     */
    public Pose localize(boolean isRed) {
        int goalTag = FieldPositions.goalTagId(isRed);
        if (goalTag >= 0 && !getTag(goalTag).valid)
            return null;
        return localize();
    }

    /**
     * Robot field pose from AprilTag botpose (MegaTag1), converted to Pedro coordinates,
     * or null if no tag is in view. Only trust it while the robot is still — a fix taken
     * mid-motion lags and jumps the pose. Requires the BioBuzz field map on the camera
     * and the camera's mounting offset set in the web UI ("robot space" settings).
     *
     * Limelight reports FTC field coordinates (meters, origin at field center); Pedro
     * uses inches from the corner, rotated 90 degrees: x_p = y_ftc + 72, y_p = 72 - x_ftc,
     * heading_p = yaw_ftc - 90deg. (Same position conversion DECODE used on the robot.)
     * TODO(verify): drive to a known pose and compare before trusting the heading.
     */
    public Pose localize() {
        if (result == null || pipeline != PIPELINE_APRILTAG || result.getBotposeTagCount() == 0)
            return null;
        Pose3D botpose = result.getBotpose();
        if (botpose == null)
            return null;
        double x = botpose.getPosition().y * METERS_TO_INCHES + FIELD_HALF;
        double y = -botpose.getPosition().x * METERS_TO_INCHES + FIELD_HALF;
        double heading = botpose.getOrientation().getYaw(AngleUnit.RADIANS) - Math.PI / 2;
        return new Pose(x, y, normalize(heading));
    }

    // ==================== BALLS ====================

    /** Snapshot of the ball being tracked this loop. Never null — check {@link #valid}. */
    public static final class BallTarget {
        public static final BallTarget NONE = new BallTarget(false, 0, 0, 0, "", 0);

        public final boolean valid;
        /** Horizontal angle, degrees. Positive = ball is to the RIGHT. */
        public final double tx;
        /** Vertical angle, degrees. Negative = low in the frame (closer, on a down-tilted camera). */
        public final double ty;
        /** Area, % of image — grows as the robot approaches; rough distance proxy. */
        public final double area;
        public final String className;
        public final double confidence;

        BallTarget(boolean valid, double tx, double ty, double area, String className, double confidence) {
            this.valid = valid;
            this.tx = tx;
            this.ty = ty;
            this.area = area;
            this.className = className;
            this.confidence = confidence;
        }
    }

    /**
     * Best ball this loop: the largest (nearest) detection that passes the confidence
     * and class filters. Uses per-target angles, not the frame-level tx/ty, so the
     * chosen ball and its steering angle stay consistent with several balls in view.
     */
    public BallTarget getBallTarget() {
        if (result == null || pipeline != PIPELINE_BALL)
            return BallTarget.NONE;
        List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
        if (detections == null)
            return BallTarget.NONE;
        LLResultTypes.DetectorResult best = null;
        for (LLResultTypes.DetectorResult d : detections) {
            if (d.getConfidence() < MIN_BALL_CONFIDENCE || !isWantedClass(d.getClassName()))
                continue;
            if (best == null || d.getTargetArea() > best.getTargetArea())
                best = d;
        }
        if (best == null)
            return BallTarget.NONE;
        return new BallTarget(true, best.getTargetXDegrees(), best.getTargetYDegrees(),
                best.getTargetArea(), best.getClassName(), best.getConfidence());
    }

    /** Number of balls passing the filters this loop. */
    public int getBallCount() {
        if (result == null || pipeline != PIPELINE_BALL || result.getDetectorResults() == null)
            return 0;
        int n = 0;
        for (LLResultTypes.DetectorResult d : result.getDetectorResults())
            if (d.getConfidence() >= MIN_BALL_CONFIDENCE && isWantedClass(d.getClassName()))
                n++;
        return n;
    }

    private static boolean isWantedClass(String className) {
        if (BALL_CLASSES.length == 0)
            return true;
        for (String c : BALL_CLASSES)
            if (c.equalsIgnoreCase(className))
                return true;
        return false;
    }

    private static double normalize(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("pipe=%s %s tags=%d balls=%d",
                pipeline == PIPELINE_BALL ? "balls" : "tags",
                result == null ? "no-frame" : "ok", getTagCount(), getBallCount());
    }
}
