package org.firstinspires.ftc.teamcode.singleturret;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.singleturret.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.singleturret.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.singleturret.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.singleturret.subsystems.Turret;

/**
 * SINGLE SHOOTER WITH TURRET.
 * <p>
 * This is the only file that differs between the three robot code sets
 * (singleshooter / singleturret / doubleturret): it lists the robot's shooters.
 *
 * Hardware configuration names:
 *   "shooter"  flywheel motor (encoder plugged in)
 *   "turret"   turret motor (encoder plugged in) — must face straight ahead at INIT
 *   "stopper"  stopper servo
 */
public final class RobotConfig {

    public static final String NAME = "Single Turret";

    /**
     * Where the turret's pivot sits, inches from the robot's center (forward, left).
     * TODO(hardware): measure. 0, 0 = centered on the robot, like the Limelight.
     */
    public static final double TURRET_FORWARD = 0.0;
    public static final double TURRET_LEFT = 0.0;

    private RobotConfig() {}

    public static ShooterModule[] buildShooters(HardwareMap hardwareMap) {
        return new ShooterModule[]{
                new ShooterModule("Shooter",
                        // TODO(hardware): flip a direction if the part runs backward.
                        new Shooter(hardwareMap, "shooter", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "stopper"),
                        new Turret(hardwareMap, "turret", DcMotorSimple.Direction.FORWARD),
                        TURRET_FORWARD, TURRET_LEFT),
        };
    }
}
