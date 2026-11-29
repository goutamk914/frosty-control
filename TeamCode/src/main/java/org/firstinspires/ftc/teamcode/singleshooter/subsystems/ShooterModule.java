package org.firstinspires.ftc.teamcode.singleshooter.subsystems;

import android.annotation.SuppressLint;

import com.pedropathing.math.Pose;

/**
 * One complete shooter: a {@link Shooter} flywheel, its own {@link Stopper}, and
 * optionally its own {@link Turret}. A robot has one or two of these (see RobotConfig).
 * <p>
 * MOUNT OFFSET: where the shooter sits on the robot, inches from the robot's center,
 * {@code forward} toward the front and {@code left} toward the left side. Each module aims
 * from ITS OWN position on the field, so two turrets side by side get slightly different
 * angles and both point at the same target (one is closer to the goal than the other,
 * so the same angle would miss). Distance for the flywheel speed is also measured from
 * the module, not the robot center.
 * <p>
 * The stopper only opens when THIS module's flywheel is at speed and THIS module's
 * turret is on target — each shooter checks itself.
 */
public class ShooterModule {

    public final String label;
    public final Shooter shooter;
    public final Stopper stopper;
    /** null = shooter fixed to the robot (the robot turns to aim). */
    public final Turret turret;
    public final double forwardOffset, leftOffset;

    private boolean tracking = true;
    private double distanceToTarget = 0;
    private boolean fireRequested = false;  // shoot button held (fireWhenReady called, not hold)

    public ShooterModule(String label, Shooter shooter, Stopper stopper, Turret turret,
                         double forwardOffset, double leftOffset) {
        this.label = label;
        this.shooter = shooter;
        this.stopper = stopper;
        this.turret = turret;
        this.forwardOffset = forwardOffset;
        this.leftOffset = leftOffset;
        stopper.hold();
    }

    public boolean hasTurret() { return turret != null; }

    /** Field x of this shooter for a robot at this pose. */
    public double fieldX(Pose robot) {
        double h = robot.heading();
        return robot.x() + forwardOffset * Math.cos(h) - leftOffset * Math.sin(h);
    }

    /** Field y of this shooter for a robot at this pose. */
    public double fieldY(Pose robot) {
        double h = robot.heading();
        return robot.y() + forwardOffset * Math.sin(h) + leftOffset * Math.cos(h);
    }

    /**
     * Turret angle (degrees, + = left of robot-forward) that points THIS shooter at the
     * target from the robot pose: field bearing from the shooter to the target, minus heading.
     */
    public double angleTo(Pose robot, double targetX, double targetY) {
        double bearing = Math.atan2(targetY - fieldY(robot), targetX - fieldX(robot));
        return Math.toDegrees(normalize(bearing - robot.heading()));
    }

    /** Aim (if there's a turret and tracking is on) and match the flywheel to the distance. Every loop. */
    public void update(Pose robot, double targetX, double targetY) {
        distanceToTarget = Math.hypot(targetX - fieldX(robot), targetY - fieldY(robot));
        if (turret != null && tracking)
            turret.setAngle(angleTo(robot, targetX, targetY));
        shooter.setRelativeVelocity(distanceToTarget);
        shooter.update();
        stopper.update();
    }

    /** Flywheel at speed and (if it has one) turret on target. */
    public boolean isReady() {
        return shooter.isAtSpeed() && (turret == null || !tracking || turret.isAligned());
    }

    /** Open the stopper only when this shooter is ready; otherwise keep it closed. */
    public void fireWhenReady() {
        fireRequested = true;
        if (isReady())
            stopper.fire();
        else
            stopper.hold();
    }

    /** Open the stopper now, whatever the flywheel speed or turret aim (TeleOp right trigger). */
    public void fireNow() {
        fireRequested = true;
        stopper.fire();
    }

    public void hold() {
        fireRequested = false;
        stopper.hold();
    }

    /** false = turret goes to straight ahead and stays there. */
    public void setTracking(boolean tracking) {
        this.tracking = tracking;
        if (turret != null && !tracking)
            turret.setAngle(0);
    }

    public double getDistanceToTarget() { return distanceToTarget; }

    public void stop() {
        shooter.stop();
        stopper.hold();
        if (turret != null)
            turret.stop();
    }

    private static double normalize(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @SuppressLint("DefaultLocale")
    public String getTelemetry() {
        return String.format("%s %s | %.0fin%s | stopper %s", isReady() ? "READY" : "wait",
                shooter.getTelemetry(), distanceToTarget,
                turret == null ? "" : " | turret " + turret.getTelemetry(),
                stopper.isFiring() ? "OPEN" : "closed");
    }

    /**
     * Stopper diagnostic: the position last sent to the servo and why it is open or closed.
     * The servo has no feedback, so this shows the command sent, not where the arm actually is.
     */
    @SuppressLint("DefaultLocale")
    public String getStopperTelemetry() {
        String reason;
        if (stopper.isFiring())
            reason = "OPEN";
        else if (!fireRequested)
            reason = "closed: shoot not pressed";
        else if (shooter.getTopSpeed() < Shooter.MIN_TOP_SPEED)
            reason = String.format("closed: flywheel reads %.0f — check its encoder cable / direction",
                    shooter.getVelocity());
        else if (shooter.isSpinningUp())
            reason = String.format("closed: flywheel spinning up (%.0f, top so far %.0f)",
                    shooter.getVelocity(), shooter.getTopSpeed());
        else if (!shooter.isAtSpeed())
            reason = String.format("closed: flywheel %.0f, needs %.0f (target %.0f, top %.0f)",
                    shooter.getVelocity(), shooter.getReadyVelocity() - Shooter.READY_BELOW,
                    shooter.getTargetVelocity(), shooter.getTopSpeed());
        else
            reason = "closed: turret not on target";
        return String.format("sent %.2f (HOLD %.2f, FIRE %.2f) | %s",
                stopper.getPosition(), Stopper.HOLD_POSITION, Stopper.FIRE_POSITION, reason);
    }
}
