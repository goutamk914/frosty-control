package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Limelight.BallTarget;

/**
 * Vision-guided ball collection for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * Chases balls seen by the Limelight (ball pipeline), one after another, until the intake
 * holds {@link BallCounter#MAX_BALLS} — or until no ball has been found for
 * {@link #SEARCH_TIMEOUT_S}. Shared by Auto (COLLECT state), TeleOp (hold-to-chase)
 * and BallIntakeTest.
 *
 * USE:
 *   controller.begin();            // once, to engage
 *   every loop:
 *     limelight.update(); intake.update();   // the OpMode owns these
 *     controller.update();         // issues this loop's drive command
 *     follower.update();
 *   controller.isDone()            // FULL or GAVE_UP
 *   controller.end();              // stop driving/intake, switch the Limelight back to tags
 *
 * HOW ONE BALL IS CAUGHT: steer on tx while the ball is in view (slowing the forward
 * push when it's far off-center so we turn toward it first). A floor ball drops out of
 * the bottom of the frame just before it reaches the intake, so once the ball has been
 * "close" and then vanishes we drive straight ahead blind for a moment and let the
 * entry sensor confirm it. After a catch we go straight back to searching.
 *
 * GEOFENCE: with {@link #setBounds} set, the robot won't drive further toward a
 * boundary its body has already reached — it can still turn and back away — so a
 * ball near a wall or across a line can't drag the robot somewhere illegal.
 */
public class BallIntakeController {

    // ===== STEERING =====
    /** Turn power per degree of tx. */
    private static final double STEER_KP = 0.020;
    /**
     * Maps "ball on the right" (tx > 0) to the turn that faces it. Pedro's manual turn is
     * positive = counter-clockwise (left), so a ball on the right needs a negative turn.
     * FLIP THIS FIRST if the robot turns away from balls.
     */
    private static final double STEER_SIGN = -1.0;
    private static final double MAX_TURN = 0.5;
    private static final double TX_DEADBAND_DEG = 2.0;

    // ===== DRIVING =====
    private static final double FORWARD_POWER = 0.45;
    private static final double BLIND_FORWARD_POWER = 0.30;
    /** Past this |tx| the robot turns in place before driving forward. */
    private static final double TX_FULL_STOP_DEG = 25.0;
    private static final double SEARCH_TURN_POWER = 0.22;

    // ===== "CLOSE" = about to leave the bottom of the frame (TODO tune on the field) =====
    private static final double CLOSE_AREA_PCT = 4.0;
    private static final double CLOSE_TY_DEG = -12.0;

    // ===== TIMEOUTS =====
    /** No ball seen for this long while searching -> give up (auto moves to a new spot). */
    public static final double SEARCH_TIMEOUT_S = 2.5;
    /** Tolerated dropout while tracking a far ball before re-searching. */
    private static final double LOST_REACQUIRE_S = 0.4;
    /** Hard cap on the blind final drive. */
    private static final double BLIND_DRIVE_TIMEOUT_S = 1.0;

    public enum State {
        IDLE,        // not engaged
        SEARCHING,   // turning in place looking for a ball
        TRACKING,    // ball in view: steering + driving at it
        BLIND_DRIVE, // ball was close and left the frame: drive straight, wait for the sensor
        FULL,        // intake holds MAX_BALLS — done
        GAVE_UP      // nothing found within SEARCH_TIMEOUT_S — done
    }

    private final Follower follower;
    private final Limelight limelight;
    private final Intake intake;

    private State state = State.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime lostTimer = new ElapsedTime();
    private boolean wasClose = false;
    private int countAtLastCatch = 0;
    private double lastTxSign = 1.0;     // search toward the side the last ball was on
    private BallTarget lastTarget = BallTarget.NONE;
    private int caught = 0, missed = 0;

    private double[] bounds = null;      // {minX, maxX, minY, maxY}, null = no geofence

    public BallIntakeController(Follower follower, Limelight limelight, Intake intake) {
        this.follower = follower;
        this.limelight = limelight;
        this.intake = intake;
    }

    /** Restrict where the chase may drive: {minX, maxX, minY, maxY} in field inches, or null. */
    public void setBounds(double[] bounds) {
        this.bounds = bounds;
    }

    /** Engage: ball pipeline on, intake collecting, start searching. */
    public void begin() {
        limelight.useBallPipeline();
        intake.collect();
        countAtLastCatch = intake.getCount();
        wasClose = false;
        caught = 0;
        missed = 0;
        transitionTo(intake.isFull() ? State.FULL : State.SEARCHING);
    }

    /** Disengage: stop the drive and intake, switch the Limelight back to AprilTags. */
    public void end() {
        if (state == State.IDLE)
            return;
        follower.manual(0, 0, 0);
        intake.stop();
        limelight.useAprilTagPipeline();
        state = State.IDLE;
    }

    /** One step. Call every loop after the Limelight and intake have been updated. */
    public State update() {
        if (state == State.IDLE)
            begin();

        // Did the entry sensor count a new ball since the last catch?
        if (intake.getCount() > countAtLastCatch) {
            countAtLastCatch = intake.getCount();
            caught++;
            wasClose = false;
            transitionTo(State.SEARCHING);
        } else if (intake.getCount() < countAtLastCatch) {
            countAtLastCatch = intake.getCount(); // a ball left (eject) — keep the baseline honest
        }
        if (intake.isFull())
            transitionTo(State.FULL);

        // Keep the intake running while chasing (collect() refuses once full).
        if (state != State.FULL && state != State.GAVE_UP && !intake.isCollecting())
            intake.collect();

        BallTarget target = limelight.getBallTarget();
        lastTarget = target;
        if (target.valid && Math.abs(target.tx) > TX_DEADBAND_DEG)
            lastTxSign = Math.signum(target.tx);

        switch (state) {
            case SEARCHING:
                if (target.valid) {
                    transitionTo(State.TRACKING);
                    driveTowards(target);
                } else if (stateTimer.seconds() > SEARCH_TIMEOUT_S) {
                    stopDrive();
                    transitionTo(State.GAVE_UP);
                } else {
                    drive(0, STEER_SIGN * lastTxSign * SEARCH_TURN_POWER);
                }
                break;

            case TRACKING:
                if (target.valid) {
                    lostTimer.reset();
                    if (isClose(target))
                        wasClose = true;
                    driveTowards(target);
                } else if (wasClose) {
                    // Dropped out the bottom of the frame on final approach.
                    transitionTo(State.BLIND_DRIVE);
                    drive(BLIND_FORWARD_POWER, 0);
                } else if (lostTimer.seconds() > LOST_REACQUIRE_S) {
                    transitionTo(State.SEARCHING);
                    stopDrive();
                } else {
                    stopDrive(); // brief flicker — wait for it to come back
                }
                break;

            case BLIND_DRIVE:
                // Success is detected at the top of update() via the ball count.
                if (stateTimer.seconds() > BLIND_DRIVE_TIMEOUT_S) {
                    missed++;
                    wasClose = false;
                    transitionTo(State.SEARCHING);
                    stopDrive();
                } else {
                    drive(BLIND_FORWARD_POWER, 0);
                }
                break;

            case FULL:
            case GAVE_UP:
            default:
                stopDrive();
                break;
        }
        return state;
    }

    private void driveTowards(BallTarget target) {
        double turn = 0;
        if (Math.abs(target.tx) > TX_DEADBAND_DEG)
            turn = clamp(STEER_SIGN * STEER_KP * target.tx, -MAX_TURN, MAX_TURN);
        double aimFactor = Math.max(0.0, 1.0 - Math.abs(target.tx) / TX_FULL_STOP_DEG);
        drive(FORWARD_POWER * aimFactor, turn);
    }

    /** Robot-centric forward + turn, with the geofence applied to the forward part. */
    private void drive(double forward, double turn) {
        if (forward > 0 && !forwardAllowed(follower.pose()))
            forward = 0;
        follower.manual(forward, 0, turn);
    }

    /** False if driving forward would push the robot's body further past a boundary. */
    private boolean forwardAllowed(Pose pose) {
        if (bounds == null)
            return true;
        double r = org.firstinspires.ftc.teamcode.singleshooter.FieldPositions.ROBOT_RADIUS;
        double dx = Math.cos(pose.heading());
        double dy = Math.sin(pose.heading());
        if (pose.x() - r <= bounds[0] && dx < 0) return false;
        if (pose.x() + r >= bounds[1] && dx > 0) return false;
        if (pose.y() - r <= bounds[2] && dy < 0) return false;
        if (pose.y() + r >= bounds[3] && dy > 0) return false;
        return true;
    }

    private boolean isClose(BallTarget target) {
        return target.area >= CLOSE_AREA_PCT || target.ty <= CLOSE_TY_DEG;
    }

    private void transitionTo(State next) {
        if (state != next)
            stateTimer.reset();
        state = next;
    }

    private void stopDrive() {
        follower.manual(0, 0, 0);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    public State getState() { return state; }

    /** True once the chase is over: FULL or GAVE_UP. */
    public boolean isDone() { return state == State.FULL || state == State.GAVE_UP; }

    public BallTarget getLastTarget() { return lastTarget; }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%s %.1fs | caught %d missed %d | ball %s tx=%.1f ty=%.1f a=%.1f%s",
                state, stateTimer.seconds(), caught, missed,
                lastTarget.valid ? "Y" : "-", lastTarget.tx, lastTarget.ty, lastTarget.area,
                wasClose ? " close" : "");
    }
}
