package org.firstinspires.ftc.teamcode.doubleturret;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.doubleturret.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.doubleturret.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.doubleturret.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.doubleturret.subsystems.Turret;

/**
 * DOUBLE SHOOTER, DOUBLE TURRET.
 * <p>
 * This is the only file that differs between the three robot code sets
 * (singleshooter / singleturret / doubleturret): it lists the robot's shooters.
 * <p>
 * Two shooters side by side, each with its own turret and its own stopper. Each turret
 * aims from its OWN position on the robot (see {@link ShooterModule}), so both point at
 * the same spot on the hive even though one is closer to it than the other — a shared
 * angle would make one of them miss. Each stopper opens only when its own flywheel is at
 * speed and its own turret is on target.
 *
 * Hardware configuration names:
 *   "leftShooter",  "rightShooter"   flywheel motors (encoders plugged in)
 *   "leftTurret",   "rightTurret"    turret motors (encoders plugged in) — straight ahead at INIT
 *   "leftStopper",  "rightStopper"   stopper servos
 */
public final class RobotConfig {

    public static final String NAME = "Double Turret";

    /**
     * Distance between the two turret pivots (shooter centers), inches. The shooters are
     * 2-3 in apart, so the centers are about 5-6 in apart. TODO(hardware): measure.
     */
    public static final double SHOOTER_SPACING = 5.5;
    /** How far forward of the robot's center the turret pivots sit, inches. TODO(hardware): measure. */
    public static final double TURRET_FORWARD = 0.0;

    private RobotConfig() {}

    public static ShooterModule[] buildShooters(HardwareMap hardwareMap) {
        return new ShooterModule[]{
                // TODO(hardware): flip a direction if that part runs backward.
                new ShooterModule("Left shooter",
                        new Shooter(hardwareMap, "leftShooter", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "leftStopper"),
                        new Turret(hardwareMap, "leftTurret", DcMotorSimple.Direction.FORWARD),
                        TURRET_FORWARD, +SHOOTER_SPACING / 2),
                new ShooterModule("Right shooter",
                        new Shooter(hardwareMap, "rightShooter", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "rightStopper"),
                        new Turret(hardwareMap, "rightTurret", DcMotorSimple.Direction.FORWARD),
                        TURRET_FORWARD, -SHOOTER_SPACING / 2),
        };
    }
}
