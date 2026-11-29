package org.firstinspires.ftc.teamcode.frosty.hw;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.frosty.collection.CollectionController;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;

/**
 * The boundary between frosty's pure code and Pedro Pathing 3.0.1. API calls used here were
 * checked against the installed core-3.0.1.jar bytecode:
 * <ul>
 *   <li>{@code Paths.line(Pose, Pose).linear(Pose, Pose)} — straight path, heading interpolated.</li>
 *   <li>{@code Follower.follow(Path)}, {@code following()}, {@code manual(fwd, strafe, turn)}
 *       (clears path state, mode MANUAL), {@code stop()} (clears path state, mode IDLE),
 *       {@code pose()}, {@code setPose(Pose)}.</li>
 *   <li>{@code PinpointLocalizer.setPose} calls {@code GoBildaPinpointDriver.setPosition}: it
 *       rewrites the Pinpoint's position estimate (it does not reset encoders).</li>
 * </ul>
 * Both frames are the same (Pedro field frame, inches, radians), so conversion is 1:1.
 */
public final class PedroAdapters {

    private PedroAdapters() {}

    public static Pose toPedro(Pose2d p) {
        return new Pose(p.x, p.y, p.heading);
    }

    public static Pose2d fromPedro(Pose p) {
        return new Pose2d(p.x(), p.y(), p.heading());
    }

    /** Collection's drivetrain port over Pedro's follower. Pedro supplies path following only. */
    public static CollectionController.NavigationPort navigation(final Follower f) {
        return new CollectionController.NavigationPort() {
            @Override
            public void follow(Pose2d from, Pose2d to) {
                Pose a = toPedro(from), b = toPedro(to);
                f.follow(Paths.line(a, b).linear(a, b));
            }

            @Override
            public boolean following() {
                return f.following();
            }

            @Override
            public void manual(double forward, double strafe, double turn) {
                f.manual(forward, strafe, turn);
            }

            @Override
            public void stop() {
                f.stop();
            }
        };
    }

    /** Pose writes for Project 3 when Pedro's follower owns the localizer (autos). */
    public static LocalizationManager.PoseIO followerPoseIO(final Follower f) {
        return new LocalizationManager.PoseIO() {
            @Override
            public void setPose(Pose2d pose) {
                f.setPose(toPedro(pose));
            }
        };
    }

    /** Pose writes for Project 3 when a standalone localizer is used (TeleOp without the follower). */
    public static LocalizationManager.PoseIO localizerPoseIO(final Localizer l) {
        return new LocalizationManager.PoseIO() {
            @Override
            public void setPose(Pose2d pose) {
                l.setPose(toPedro(pose));
            }
        };
    }
}
