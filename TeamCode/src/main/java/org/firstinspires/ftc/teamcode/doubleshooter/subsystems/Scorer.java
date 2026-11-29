package org.firstinspires.ftc.teamcode.doubleshooter.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.doubleshooter.FieldPositions;
import org.firstinspires.ftc.teamcode.doubleshooter.RobotConfig;

/**
 * The whole scoring path: the {@link Ramp} plus every {@link ShooterModule} the robot has
 * (one or two, from {@link RobotConfig}). TeleOp and every auto drive it the same way:
 * <pre>
 *   Scorer scorer = new Scorer(hardwareMap);
 *   scorer.start();                                  // after waitForStart()
 *   every loop:  scorer.update(follower.pose(), limelight.localize(isRed), isRed);
 *   while shooting:  intake.feed(); scorer.fire();
 *   otherwise:       scorer.holdFire();
 *   end:             scorer.stop();
 * </pre>
 * AIMING: every shooter aims at the same field point, the alliance goal
 * ({@link FieldPositions#goal}). The robot pose used for aiming is the Limelight's
 * AprilTag pose when the goal tag is in view (drift-free; the camera is centered on the
 * robot) and odometry otherwise.
 * <p>
 * FIRING: the ramp carries balls up; each shooter's stopper opens only when that shooter
 * is at speed and on target (DECODE's stopper rule), so a shooter that isn't ready holds
 * its ball back.
 */
public class Scorer {

    public final Ramp ramp;
    public final ShooterModule[] modules;

    private boolean tracking = true;
    private boolean usingVision = false;

    public Scorer(HardwareMap hardwareMap) {
        ramp = new Ramp(hardwareMap);
        modules = RobotConfig.buildShooters(hardwareMap);
    }

    /** Spin every flywheel up. Call once after START. */
    public void start() {
        for (ShooterModule m : modules)
            m.shooter.start();
    }

    /**
     * Aim and set flywheel speeds. Call every loop.
     * @param odometry   follower.pose()
     * @param vision     limelight.localize(isRed), or null when the goal tag isn't visible
     */
    public void update(Pose odometry, Pose vision, boolean isRed) {
        usingVision = vision != null;
        Pose robot = usingVision ? vision : odometry;
        Pose goal = FieldPositions.goal(isRed);
        for (ShooterModule m : modules)
            m.update(robot, goal.x(), goal.y());
    }

    /** Feed balls up; each stopper opens when its shooter is ready. Call every loop while shooting. */
    public void fire() {
        ramp.start();
        for (ShooterModule m : modules)
            m.fireWhenReady();
    }

    /** Feed balls up and open every stopper now, ignoring flywheel speed and aim (TeleOp RT). */
    public void fireNow() {
        ramp.start();
        for (ShooterModule m : modules)
            m.fireNow();
    }

    /** Open every stopper now, ignoring flywheel speed and aim. Leaves the ramp alone (TeleOp B). */
    public void openStoppers() {
        for (ShooterModule m : modules)
            m.fireNow();
    }

    /** Close every stopper. Leaves the ramp alone. */
    public void closeStoppers() {
        for (ShooterModule m : modules)
            m.hold();
    }

    /** Stop feeding and close every stopper. Call every loop while not shooting. */
    public void holdFire() {
        ramp.stop();
        for (ShooterModule m : modules)
            m.hold();
    }

    /** Run the ramp backward (eject) with every stopper closed. */
    public void reverseRamp() {
        for (ShooterModule m : modules)
            m.hold();
        ramp.reverse();
    }

    /** Every shooter at speed and on target. */
    public boolean isReady() {
        for (ShooterModule m : modules)
            if (!m.isReady())
                return false;
        return true;
    }

    /** true if the shooters rotate on their own; false = the robot must turn to aim. */
    public boolean hasTurrets() {
        for (ShooterModule m : modules)
            if (!m.hasTurret())
                return false;
        return true;
    }

    /** Turret tracking on/off (off = turrets go straight ahead). No effect without turrets. */
    public void setTracking(boolean tracking) {
        this.tracking = tracking;
        for (ShooterModule m : modules)
            m.setTracking(tracking);
    }

    public boolean isTracking() { return tracking; }

    /** Last update aimed from the Limelight pose (true) or odometry (false). */
    public boolean isUsingVision() { return usingVision; }

    public void stop() {
        ramp.stop();
        for (ShooterModule m : modules)
            m.stop();
    }
}
