package org.firstinspires.ftc.teamcode.doubleshooter.subsystems;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.doubleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Limelight.TagTarget;

/**
 * Turn-to-goal math shared by Auto and TeleOp. Returns a robot-centric turn power
 * (positive = counter-clockwise, matching {@code follower.manual(fwd, strafe, turn)}).
 *
 * Prefers the goal AprilTag when it's in view (aims at what the camera actually sees,
 * immune to odometry drift); falls back to odometry heading-to-goal otherwise.
 *
 * Gains follow DECODE's tuned aim controller: P plus a static-friction feedforward
 * (kS), because below ~0.05 power a mecanum drive doesn't rotate at all and P alone
 * stalls short of the target.
 */
public class GoalAim {

    private static final double TAG_KP = 0.015;        // power per degree of tag tx
    private static final double HEADING_KP = 0.9;      // power per radian of heading error
    private static final double KS = 0.05;             // static-friction feedforward
    private static final double MAX_TURN = 0.5;
    /** Aligned when within this many degrees. */
    public static final double TOLERANCE_DEG = 1.5;
    /**
     * Mounting correction: tx reading when the robot is truly pointed at the goal
     * (camera off-center or angled). TODO(tune) on the practice field.
     */
    private static final double TAG_TX_OFFSET_DEG = 0.0;

    private GoalAim() {}

    /** Heading error to aim at, degrees, positive = turn left. NaN if nothing to aim at. */
    public static double errorDeg(Pose pose, boolean isRed, TagTarget tag) {
        if (tag != null && tag.valid)
            return -(tag.tx - TAG_TX_OFFSET_DEG); // tag to the right (tx>0) -> turn right (negative)
        if (pose == null)
            return Double.NaN;
        return Math.toDegrees(FieldPositions.headingErrorToGoal(pose, isRed));
    }

    /** Turn power that reduces the aim error; 0 once inside tolerance. */
    public static double turnPower(Pose pose, boolean isRed, TagTarget tag) {
        double err = errorDeg(pose, isRed, tag);
        if (Double.isNaN(err) || Math.abs(err) < TOLERANCE_DEG)
            return 0;
        double kp = (tag != null && tag.valid) ? TAG_KP : Math.toRadians(HEADING_KP);
        double power = kp * err + Math.signum(err) * KS;
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, power));
    }

    public static boolean isAligned(Pose pose, boolean isRed, TagTarget tag) {
        double err = errorDeg(pose, isRed, tag);
        return !Double.isNaN(err) && Math.abs(err) < TOLERANCE_DEG;
    }
}
