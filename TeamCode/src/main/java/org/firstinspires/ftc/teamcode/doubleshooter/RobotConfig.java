package org.firstinspires.ftc.teamcode.doubleshooter;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.doubleshooter.subsystems.Stopper;

/**
 * DOUBLE SHOOTER, NO TURRET.
 * <p>
 * This is the only file that differs between the robot code sets
 * (singleshooter / doubleshooter / singleturret / doubleturret): it lists the robot's shooters.
 * <p>
 * Same robot as Single Shooter, but with two flywheels side by side, each with its own
 * stopper. Both are fixed to the robot, so the robot turns to aim (LT in TeleOp; the autos
 * drive a short approach path that ends facing the hive), exactly like Single Shooter.
 * Each stopper opens only when its own flywheel is at speed.
 *
 * Hardware configuration names:
 *   "leftShooter",  "rightShooter"   flywheel motors (encoders plugged in)
 *   "leftStopper",  "rightStopper"   stopper servos
 */
public final class RobotConfig {

    public static final String NAME = "Double Shooter";

    /**
     * Distance between the two shooter centers, inches. Each shooter's flywheel speed is set
     * from its own distance to the hive. TODO(hardware): measure.
     */
    public static final double SHOOTER_SPACING = 5.5;

    private RobotConfig() {}

    public static ShooterModule[] buildShooters(HardwareMap hardwareMap) {
        return new ShooterModule[]{
                // TODO(hardware): flip a direction if that flywheel spins backward.
                new ShooterModule("Left shooter",
                        new Shooter(hardwareMap, "leftShooter", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "leftStopper"),
                        null,   // no turret
                        0, +SHOOTER_SPACING / 2),
                new ShooterModule("Right shooter",
                        new Shooter(hardwareMap, "rightShooter", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "rightStopper"),
                        null,   // no turret
                        0, -SHOOTER_SPACING / 2),
        };
    }
}
