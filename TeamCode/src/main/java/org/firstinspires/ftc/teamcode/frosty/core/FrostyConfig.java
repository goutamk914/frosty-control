package org.firstinspires.ftc.teamcode.frosty.core;

import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

/**
 * Every tunable value used by the three Frosty projects, in one place, with units and status.
 * <p>
 * HOW TO CALIBRATE: run the diagnostic OpMode named next to each group, then replace
 * {@code Param.provisional(...)} with {@code Param.measured(name, value, unit,
 * "who, date, OpMode/log file", meaning)}. Never mark a value MEASURED unless it was measured
 * on Frosty. docs/frosty/CALIBRATION_CHECKLIST.md lists the steps in order.
 * <p>
 * FEATURE SWITCHES: each feature has an ENABLED flag (default false) AND requires every
 * param it depends on to be calibrated; see {@link #allCalibrated}. A disabled feature
 * reports why on telemetry and in the log instead of running on guesses.
 * <p>
 * Status on 2026-11-28 (code written offline, nothing measured): Frosty has a Pinpoint
 * and a working flywheel encoder; it has NO Limelight mounted and NO intake ball sensors.
 */
public final class FrostyConfig {

    private FrostyConfig() {}

    /** Bump when any value below changes; written into every log header. */
    public static final String CONFIG_VERSION = "frosty-config-0.1.0";

    // ======================================================================= FEATURES
    /** Feature switches. All OFF until calibrated and tested. */
    public static final class Features {
        /** Project 1: driver-held shooting assist in FrostyAssistTeleOp. */
        public static final boolean SHOOT_ASSIST = false;
        /** Project 1: use camera HIVE-state observation (needs a mounted Limelight). */
        public static final boolean HIVE_VISION = false;
        /** Project 3: apply camera corrections to the pose (otherwise log-only). */
        public static final boolean POSE_CORRECTION = false;
        /** Project 2: adaptive collection in FrostyCollectionAuto. */
        public static final boolean ADAPTIVE_COLLECTION = false;
        /**
         * Project 1: allow feeding when the HIVE state is not observed (odometry-only aim).
         * Off by default: without a camera the assist cannot see a tip, so it must not feed.
         */
        public static final boolean FEED_WITHOUT_HIVE_STATE = false;
        /**
         * The team ran Pedro AutoTune on Frosty but the values are NOT in pedro/Constants.java
         * (every gain there is 0). Set true only after pasting them in; until then nothing that
         * follows a Pedro path may run, and Pinpoint pod offsets (0) make odometry approximate.
         */
        public static final boolean PEDRO_CONSTANTS_FILLED = false;

        private Features() {}
    }

    // ======================================================================= ROBOT
    /** Robot geometry. Measure with a tape on Frosty. */
    public static final class Robot {
        public static final Param LENGTH = Param.provisional("robot.length", 18.0, "in",
                "FieldPositions.ROBOT_LENGTH placeholder", "front-to-back size incl. bumpers/mechanisms");
        public static final Param WIDTH = Param.provisional("robot.width", 18.0, "in",
                "FieldPositions.ROBOT_WIDTH placeholder", "side-to-side size");
        /** Intake mouth center, robot frame. */
        public static final Param INTAKE_FORWARD = Param.provisional("robot.intakeForward", 9.0, "in",
                "guess: front edge of an 18 in robot", "intake mouth, forward of rotation center");
        public static final Param INTAKE_WIDTH = Param.provisional("robot.intakeWidth", 10.0, "in",
                "guess", "usable intake opening width");

        /** Half-diagonal: smallest circle containing the robot footprint. */
        public static double radius() {
            return Math.hypot(LENGTH.value, WIDTH.value) / 2.0;
        }

        private Robot() {}
    }

    // ======================================================================= FIELD
    /** Field facts from the BIOBUZZ manual (TU11 inferred from page assets; verify). */
    public static final class Field {
        public static final Param HIVE_CENTER_X = Param.fromManual("field.hiveCenterX", 72.0, "in",
                "CM 9.6: HIVE Structure at the center of the FIELD", "HIVE frame center, field x");
        public static final Param HIVE_CENTER_Y = Param.fromManual("field.hiveCenterY", 72.0, "in",
                "CM 9.6", "HIVE frame center, field y");
        public static final Param HIVE_BASE_WIDTH = Param.fromManual("field.hiveBaseWidth", 49.46, "in",
                "CM 9.6.1", "frame footprint, long side");
        public static final Param HIVE_BASE_DEPTH = Param.fromManual("field.hiveBaseDepth", 38.95, "in",
                "CM 9.6.1", "frame footprint, short side");
        public static final Param HIVE_PIVOT_HEIGHT = Param.fromManual("field.hivePivotHeight", 43.95, "in",
                "CM 9.6.1", "pivot axis height above the tiles");
        public static final Param CELL_SPACING = Param.fromManual("field.cellSpacing", 18.8, "in",
                "CM 9.6.2", "distance between the two CELLS of one HIVE");
        /** Frame orientation is not given in text we read: keep-out uses a circle until measured. */
        public static final Param HIVE_KEEPOUT_MARGIN = Param.provisional("field.hiveKeepoutMargin", 4.0, "in",
                "guess", "extra clearance around the HIVE frame for planned paths");
        public static final Param POLLEN_DIAMETER = Param.fromManual("field.pollenDiameter", 2.8, "in",
                "CM 9.8", "POLLEN ball diameter (balls vary; not perfectly spherical)");
        public static final Param NECTAR_DIAMETER = Param.fromManual("field.nectarDiameter", 3.6, "in",
                "CM 9.8", "NECTAR ball diameter");
        public static final Param MAX_CONTROLLED = Param.fromManual("field.maxControlled", 4, "elements",
                "CM G407", "robot may not CONTROL more than 4 scoring elements");

        /** Radius of the keep-out circle around the HIVE frame (frame half-diagonal + margin). */
        public static double hiveKeepoutRadius() {
            return Math.hypot(HIVE_BASE_WIDTH.value, HIVE_BASE_DEPTH.value) / 2.0 + HIVE_KEEPOUT_MARGIN.value;
        }

        private Field() {}
    }

    // ======================================================================= CAMERA
    /** Limelight mounting. NOT MOUNTED on Frosty as of 2026-11-28: all provisional. */
    public static final class Camera {
        public static final Param FORWARD = Param.provisional("camera.forward", 0.0, "in",
                "no camera mounted", "lens position forward of rotation center");
        public static final Param LEFT = Param.provisional("camera.left", 0.0, "in",
                "no camera mounted", "lens position left of rotation center");
        public static final Param HEIGHT = Param.provisional("camera.height", 10.0, "in",
                "no camera mounted", "lens height above the tiles");
        public static final Param YAW = Param.provisional("camera.yaw", 0.0, "deg",
                "no camera mounted", "camera yaw relative to robot forward, CCW+");
        public static final Param PITCH = Param.provisional("camera.pitch", 0.0, "deg",
                "no camera mounted", "camera pitch, UP positive (tilt up to see HIVE tags)");
        /**
         * Hub-side delay not covered by the Limelight's own latency fields (USB/Ethernet
         * transport before the SDK timestamps the result). Measure with FrostyVisionCapture's
         * latency test; 0 until then.
         */
        public static final Param TRANSPORT_LATENCY = Param.provisional("camera.transportLatency", 0.0, "ms",
                "unmeasured; assumed 0", "added to camera-reported latency to estimate capture time");

        /** Camera pose in the robot frame (heading = yaw). */
        public static Pose2d mountPose() {
            return new Pose2d(FORWARD.value, LEFT.value, YAW.rad());
        }

        private Camera() {}
    }

    // ======================================================================= VISION
    public static final class Vision {
        public static final int PIPELINE_TAGS = 0;
        public static final int PIPELINE_BALLS = 1;
        public static final Param MAX_FRAME_AGE = Param.provisional("vision.maxFrameAge", 150, "ms",
                "existing Limelight.MAX_STALENESS_MS", "older frames are treated as no data");
        public static final Param PIPELINE_SETTLE = Param.provisional("vision.pipelineSettle", 150, "ms",
                "guess; measure with FrostyVisionCapture", "ignore frames this long after a pipeline switch");
        public static final Param MIN_BALL_CONFIDENCE = Param.provisional("vision.minBallConfidence", 0.5, "0..1",
                "existing Limelight.MIN_BALL_CONFIDENCE", "detector confidence floor (detector's own score, not a probability)");
        public static final Param POLL_RATE = Param.provisional("vision.pollRate", 100, "Hz",
                "existing Limelight setPollRateHz(100)", "SDK poll rate for Limelight results");

        private Vision() {}
    }

    // ======================================================================= HIVE STATE
    /** HIVE-state estimator thresholds (Project 1). Calibrate from recorded tip videos + logs. */
    public static final class Hive {
        public static final Param STABLE_FRAMES = Param.provisional("hive.stableFrames", 5, "frames",
                "guess", "consecutive consistent frames before READY");
        public static final Param STABLE_TIME = Param.provisional("hive.stableTime", 200, "ms",
                "guess", "and at least this long consistent before READY");
        public static final Param MOTION_RATE = Param.provisional("hive.motionRate", 20, "deg/s",
                "guess", "tag vertical-angle rate (after removing robot motion) that means MOVING");
        public static final Param ROBOT_TURN_LIMIT = Param.provisional("hive.robotTurnLimit", 90, "deg/s",
                "guess", "above this robot yaw rate the motion test is not trusted (state UNKNOWN)");
        public static final Param TY_JUMP = Param.provisional("hive.tyJump", 4, "deg",
                "guess", "frame-to-frame ty change (robot-motion compensated) that means MOVING");
        public static final Param UNKNOWN_AFTER = Param.provisional("hive.unknownAfter", 120, "ms",
                "guess", "no detection for this long -> UNKNOWN (not a tip)");
        public static final Param LOST_AFTER = Param.provisional("hive.lostAfter", 600, "ms",
                "guess", "no detection for this long -> LOST");
        public static final Param MOVING_HOLD = Param.provisional("hive.movingHold", 400, "ms",
                "guess", "stay MOVING at least this long after the last motion evidence");

        private Hive() {}
    }

    // ======================================================================= AIM
    /** Turn-to-target controller and tolerance (Project 1). Calibrate with FrostyAimCalibration. */
    public static final class Aim {
        public static final Param ENTER_TOL = Param.provisional("aim.enterTol", 1.5, "deg",
                "DECODE GoalAim.TOLERANCE_DEG", "aligned when |error| <= this");
        public static final Param EXIT_TOL = Param.provisional("aim.exitTol", 2.5, "deg",
                "guess", "no longer aligned when |error| > this (hysteresis)");
        public static final Param KP = Param.provisional("aim.kP", 0.015, "power/deg",
                "DECODE GoalAim.TAG_KP", "turn power per degree of error");
        public static final Param KS = Param.provisional("aim.kS", 0.05, "power",
                "DECODE: below ~0.05 a mecanum drive does not rotate", "static-friction feedforward");
        public static final Param MAX_TURN = Param.provisional("aim.maxTurn", 0.5, "power",
                "DECODE GoalAim.MAX_TURN", "turn power cap during assist");
        public static final Param TX_OFFSET = Param.provisional("aim.txOffset", 0.0, "deg",
                "unmeasured", "tx reading when Frosty is truly aimed at the CELL center");
        public static final Param DRIVER_OVERRIDE = Param.provisional("aim.driverOverride", 0.25, "stick",
                "guess", "|right stick x| above this cancels the assist immediately");

        private Aim() {}
    }

    // ======================================================================= FLYWHEEL
    /**
     * Frosty's 'outtake' flywheel. qual1main runs it open-loop at POWER (no speed control).
     * Velocity is READ from the encoder (works per team, 2026-11-28) in ticks/second.
     * Calibrate with FrostyFlywheelCalibration.
     */
    public static final class Flywheel {
        public static final Param POWER = Param.measured("flywheel.power", 0.56, "power",
                "team, tuned on the robot via OnBot Java 2026-11-02 (commit bad675f)",
                "open-loop power qual1main uses; the assist keeps the same command");
        public static final Param TICKS_PER_REV = Param.provisional("flywheel.ticksPerRev", 28, "ticks/rev",
                "assumes a goBILDA 6000 RPM (1:1) motor like DECODE; motor model unconfirmed",
                "encoder counts per motor revolution");
        public static final Param GEAR_RATIO = Param.provisional("flywheel.gearRatio", 1.0, "wheel rev/motor rev",
                "unconfirmed", "flywheel revs per motor rev");
        /**
         * Steady-state speed at POWER with a charged battery. NaN = not measured, so the
         * assist will never report the flywheel ready. This is deliberate.
         */
        public static final Param READY_SPEED = Param.provisional("flywheel.readySpeed", Double.NaN, "ticks/s",
                "NOT MEASURED", "measured speed that counts as 'at speed'");
        public static final Param TOL_BELOW = Param.provisional("flywheel.tolBelow", 40, "ticks/s",
                "DECODE Shooter.READY_BELOW", "ready if speed >= READY_SPEED - this");
        public static final Param TOL_ABOVE = Param.provisional("flywheel.tolAbove", 45, "ticks/s",
                "DECODE Shooter.READY_ABOVE", "ready if speed <= READY_SPEED + this");
        public static final Param HYST = Param.provisional("flywheel.hyst", 20, "ticks/s",
                "guess", "extra band before 'ready' drops out");
        /** Launch evidence: a ball passing through the flywheel slows it. */
        public static final Param LAUNCH_DIP = Param.provisional("flywheel.launchDip", 80, "ticks/s",
                "guess; measure dip size with FrostyFlywheelCalibration", "speed drop that counts as a launch event");
        public static final Param LAUNCH_WINDOW = Param.provisional("flywheel.launchWindow", 500, "ms",
                "guess", "look for the dip this long after the stopper opens");

        /** Encoder ticks/s -> flywheel RPM. */
        public static double ticksPerSecToRpm(double ticksPerSec) {
            return ticksPerSec / TICKS_PER_REV.value * 60.0 * GEAR_RATIO.value;
        }

        private Flywheel() {}
    }

    // ======================================================================= FEED
    /** Stopper + intake feed timing (Project 1). Calibrate with FrostyFlywheelCalibration + video. */
    public static final class Feed {
        public static final Param READY_DWELL = Param.provisional("feed.readyDwell", 200, "ms",
                "guess", "all readiness conditions must hold this long before FEED");
        public static final Param MAX_FEED = Param.provisional("feed.maxFeed", 1500, "ms",
                "guess", "a single FEED state never lasts longer than this");
        public static final Param SERVO_TRAVEL = Param.provisional("feed.servoTravel", 150, "ms",
                "guess; film StopperTest", "stopper servo HOLD<->FIRE travel time");
        public static final Param ACQUIRE_TIMEOUT = Param.provisional("feed.acquireTimeout", 2000, "ms",
                "guess", "give up looking for the target after this long (-> FAULT, driver keeps control)");
        public static final Param ALIGN_TIMEOUT = Param.provisional("feed.alignTimeout", 2500, "ms",
                "guess", "give up aligning after this long");
        public static final Param RECOVER_TIMEOUT = Param.provisional("feed.recoverTimeout", 2500, "ms",
                "guess", "max time to regain READY after a tip/loss before FAULT");

        private Feed() {}
    }

    // ======================================================================= LOCALIZATION
    /** Project 3 acceptance gate and correction. Calibrate with FrostyLocalizationDiagnostic. */
    public static final class Loc {
        public static final Param HISTORY_SAMPLES = Param.provisional("loc.historySamples", 400, "samples",
                "covers ~2 s at 5 ms loops", "odometry pose history length");
        public static final Param MAX_MEAS_AGE = Param.provisional("loc.maxMeasAge", 250, "ms",
                "guess", "reject a measurement captured longer ago than this");
        public static final Param MIN_TAGS = Param.provisional("loc.minTags", 2, "tags",
                "guess: one cluster has 4 tags", "fewest tags from one cluster to accept");
        public static final Param MAX_TAG_DIST = Param.provisional("loc.maxTagDist", 84, "in",
                "guess", "reject when the cluster is farther than this");
        public static final Param MAX_INNOVATION = Param.provisional("loc.maxInnovation", 6.0, "in",
                "guess", "routine updates reject a position disagreement larger than this");
        public static final Param MAX_HEADING_INNOVATION = Param.provisional("loc.maxHeadingInnovation", 5.0, "deg",
                "guess", "routine updates reject a heading disagreement larger than this");
        public static final Param MAX_SPEED = Param.provisional("loc.maxSpeed", 20, "in/s",
                "guess: DECODE trusted fixes only when still", "reject while moving faster than this");
        public static final Param MAX_TURN_RATE = Param.provisional("loc.maxTurnRate", 45, "deg/s",
                "guess", "reject while turning faster than this");
        /** Fraction of the position disagreement applied per accepted measurement. */
        public static final Param GAIN_XY = Param.provisional("loc.gainXY", 0.3, "0..1",
                "guess; set from replay of real logs", "position correction gain");
        /** Heading correction is OFF (0) until heading observability is shown on Frosty. */
        public static final Param GAIN_HEADING = Param.provisional("loc.gainHeading", 0.0, "0..1",
                "off until validated", "heading correction gain");
        public static final Param MIN_INTERVAL = Param.provisional("loc.minInterval", 100, "ms",
                "limits Pinpoint setPosition I2C writes", "minimum time between applied corrections");
        public static final Param RELOC_STILL = Param.provisional("loc.relocStill", 300, "ms",
                "DECODE: still for 300 ms", "relocalization requires the robot still this long");
        public static final Param RELOC_MAX = Param.provisional("loc.relocMax", 48, "in",
                "guess", "relocalization rejects jumps larger than this");
        public static final Param REPLAN_THRESHOLD = Param.provisional("loc.replanThreshold", 3.0, "in",
                "guess", "a correction this large pauses and replans active paths/targets");
        public static final Param MAX_TAG_SPREAD = Param.provisional("loc.maxTagSpread", 3.0, "in",
                "guess", "reject when per-tag robot poses disagree by more than this");
        public static final Param MAX_Z_ERROR = Param.provisional("loc.maxZError", 4.0, "in",
                "guess", "reject when the solved robot origin is this far above/below the tiles");
        /**
         * The Limelight Pose3D -> frosty tag-frame conversion in hw.LimelightSource has NOT been
         * checked on a real camera. Flip to true only after the PROJECT3 "tag convention" check.
         */
        public static final boolean TAG_CONVENTION_VERIFIED = false;

        /** Gate thresholds built from the params above. */
        public static org.firstinspires.ftc.teamcode.frosty.localization.MeasurementGate.Limits gateLimits() {
            return new org.firstinspires.ftc.teamcode.frosty.localization.MeasurementGate.Limits(
                    MAX_MEAS_AGE.value, MIN_TAGS.value, MAX_TAG_DIST.value, MAX_TAG_SPREAD.value,
                    MAX_Z_ERROR.value, MAX_SPEED.value, MAX_TURN_RATE.value, MAX_INNOVATION.value,
                    MAX_HEADING_INNOVATION.value, RELOC_MAX.value, MIN_INTERVAL.value,
                    Math.min(Robot.LENGTH.value, Robot.WIDTH.value) / 2.0);
        }

        /** Params that must be calibrated before CORRECT mode may run. */
        public static Param[] correctionParams() {
            return new Param[]{MAX_MEAS_AGE, MIN_TAGS, MAX_TAG_DIST, MAX_TAG_SPREAD, MAX_Z_ERROR, MAX_SPEED,
                    MAX_TURN_RATE, MAX_INNOVATION, MAX_HEADING_INNOVATION, GAIN_XY, MIN_INTERVAL,
                    Camera.FORWARD, Camera.LEFT, Camera.HEIGHT, Camera.YAW, Camera.PITCH, Camera.TRANSPORT_LATENCY};
        }

        private Loc() {}
    }

    // ======================================================================= COLLECTION
    /** Project 2 tracking, selection and recovery. Calibrate with FrostyCollectionDiagnostic. */
    public static final class Collect {
        public static final Param MAX_RANGE = Param.provisional("collect.maxRange", 60, "in",
                "guess", "ignore detections projected farther than this");
        public static final Param MIN_DEPRESSION = Param.provisional("collect.minDepression", 3.0, "deg",
                "guess", "ignore rays less than this below horizontal (range blows up)");
        public static final Param TRACK_GATE = Param.provisional("collect.trackGate", 6.0, "in",
                "guess", "a detection within this distance of a track updates it");
        public static final Param TRACK_CONFIRM_HITS = Param.provisional("collect.trackConfirmHits", 3, "frames",
                "guess", "frames before a track can be selected");
        public static final Param TRACK_EXPIRE = Param.provisional("collect.trackExpire", 1500, "ms",
                "guess", "track removed when unseen this long");
        public static final Param SPEED_EST = Param.provisional("collect.speedEst", 30, "in/s",
                "guess; replace with measured average", "for travel-time estimates only");
        public static final Param TURN_EST = Param.provisional("collect.turnEst", 180, "deg/s",
                "guess", "for travel-time estimates only");
        public static final Param W_AGE = Param.provisional("collect.wAge", 1.0, "s per s",
                "guess", "score penalty per second since last seen");
        public static final Param W_QUALITY = Param.provisional("collect.wQuality", 1.0, "s",
                "guess", "score penalty for (1 - quality)");
        public static final Param W_FAIL = Param.provisional("collect.wFail", 3.0, "s per failure",
                "guess", "score penalty per failed attempt at this track");
        public static final Param SWITCH_MARGIN = Param.provisional("collect.switchMargin", 0.75, "s",
                "guess", "switch target only if the new one is better by this much");
        public static final Param FINAL_APPROACH = Param.provisional("collect.finalApproach", 18, "in",
                "guess", "hand from Pedro path to vision servo within this distance");
        public static final Param SERVO_KP_TURN = Param.provisional("collect.servoKpTurn", 0.02, "power/deg",
                "guess", "final-approach turn gain");
        public static final Param SERVO_FWD = Param.provisional("collect.servoFwd", 0.3, "power",
                "guess", "final-approach forward power");
        public static final Param COLLECT_TIME = Param.provisional("collect.collectTime", 1200, "ms",
                "guess", "drive-through + intake window per attempt");
        public static final Param VERIFY_TIME = Param.provisional("collect.verifyTime", 600, "ms",
                "guess", "wait this long for sensor confirmation after the attempt");
        public static final Param ACQ_DEBOUNCE = Param.provisional("collect.acqDebounce", 60, "ms",
                "guess", "sensor must read 'present' this long to count");
        public static final Param ACQ_HOLD = Param.provisional("collect.acqHold", 300, "ms",
                "guess", "and still present this long later (rejects a ball that bounces out)");
        public static final Param ACQ_THRESHOLD = Param.provisional("collect.acqThreshold", Double.NaN, "in",
                "NO SENSOR ON FROSTY", "distance reading below this = ball present");
        public static final Param MAX_RETRIES = Param.provisional("collect.maxRetries", 2, "attempts",
                "guess", "retries per target before abandoning it");
        public static final Param TIME_BUDGET = Param.provisional("collect.timeBudget", 20000, "ms",
                "guess; AUTO is 30 s (CM 10.4)", "collection stops when this budget is used");
        public static final Param PATH_TIMEOUT = Param.provisional("collect.pathTimeout", 4000, "ms",
                "guess", "abandon a path segment that runs longer than this");
        public static final Param POSE_STALE = Param.provisional("collect.poseStale", 300, "ms",
                "guess", "pose unchanged this long while driving = frozen odometry -> stop");
        public static final Param SEARCH_TIMEOUT = Param.provisional("collect.searchTimeout", 3000, "ms",
                "guess", "stop (DONE) if no eligible ball is tracked within this time");
        public static final Param MAX_PICKUPS = Param.provisional("collect.maxPickups", 4, "balls",
                "upper bound from CM G407 (control <= 4); minus balls already held", "stop after this many");
        /**
         * Verified corridor {minX, maxX, minY, maxY}, FIELD inches, BLUE side (mirrored for red).
         * Placeholder copied from FieldPositions.Blue.COLLECT_BOUNDS; measure the legal AUTO area.
         */
        public static final double[] CORRIDOR_BLUE = {6, 72, 6, 120};
        public static final boolean CORRIDOR_VERIFIED = false;
        /** FrostyFixedCollectBaseline.ROUTE_BLUE matches measured Layout A. */
        public static final boolean BASELINE_ROUTE_MEASURED = false;

        /**
         * Projection radius per detector class; NaN for classes we do not collect.
         * Only POLLEN by default: G408 forbids controlling the OPPONENT's NECTAR, and the
         * detector's class names are not known yet. Add alliance-colored NECTAR classes only
         * after the model's labels are confirmed.
         */
        public static double radiusFor(String className) {
            if (className == null) return Double.NaN;
            String c = className.toLowerCase(java.util.Locale.US);
            if (c.contains("pollen") || c.contains("yellow")) return Field.POLLEN_DIAMETER.value / 2;
            return Double.NaN;
        }

        public static double[] corridor(boolean isRed) {
            double[] b = CORRIDOR_BLUE;
            return isRed ? new double[]{144 - b[1], 144 - b[0], b[2], b[3]} : b.clone();
        }

        public static org.firstinspires.ftc.teamcode.frosty.collection.CollectionController.Limits limits() {
            return new org.firstinspires.ftc.teamcode.frosty.collection.CollectionController.Limits(
                    TIME_BUDGET.value, SEARCH_TIMEOUT.value, PATH_TIMEOUT.value, COLLECT_TIME.value,
                    VERIFY_TIME.value, FINAL_APPROACH.value, SERVO_KP_TURN.value, SERVO_FWD.value,
                    Loc.REPLAN_THRESHOLD.value, (int) MAX_PICKUPS.value);
        }

        private Collect() {}
    }

    // ======================================================================= helpers

    /** True when every listed param is calibrated (MEASURED or FROM_MANUAL, non-NaN). */
    public static boolean allCalibrated(Param... ps) {
        for (Param p : ps) if (!p.isCalibrated()) return false;
        return true;
    }

    /** Names of the listed params that still block a feature. */
    public static List<String> uncalibrated(Param... ps) {
        List<String> out = new ArrayList<>();
        for (Param p : ps) if (!p.isCalibrated()) out.add(p.name);
        return out;
    }

    /** Every Param declared in this class (for the log header and the checklist generator). */
    public static List<Param> all() {
        List<Param> out = new ArrayList<>();
        for (Class<?> c : FrostyConfig.class.getDeclaredClasses()) {
            for (java.lang.reflect.Field f : c.getDeclaredFields()) {
                if (f.getType() == Param.class && Modifier.isStatic(f.getModifiers())) {
                    try {
                        out.add((Param) f.get(null));
                    } catch (IllegalAccessException e) {
                        throw new IllegalStateException("cannot read " + f, e);
                    }
                }
            }
        }
        return out;
    }

    /** Stable fingerprint of all values + statuses, logged so runs can be grouped by config. */
    public static String fingerprint() {
        long h = 1125899906842597L;
        List<Param> ps = all();
        java.util.Collections.sort(ps, new java.util.Comparator<Param>() {
            @Override
            public int compare(Param a, Param b) { return a.name.compareTo(b.name); }
        });
        for (Param p : ps) {
            String s = p.name + "=" + Double.doubleToLongBits(p.value) + p.status;
            for (int i = 0; i < s.length(); i++) h = 31 * h + s.charAt(i);
        }
        return Long.toHexString(h);
    }
}
