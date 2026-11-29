package org.firstinspires.ftc.teamcode.singleshooter;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.ShooterModule;
import org.firstinspires.ftc.teamcode.singleshooter.subsystems.Stopper;

/**
 * SINGLE SHOOTER, NO TURRET — the qual1main.java robot.
 * <p>
 * This is the only file that differs between the three robot code sets
 * (singleshooter / singleturret / doubleturret): it lists the robot's shooters.
 * The shooter is fixed to the robot, so the robot turns to aim (LT in TeleOp; the
 * autos drive a short approach path that ends facing the hive).
 *
 * Hardware configuration names:
 *   "outtake"  flywheel motor (same name as qual1main.java; encoder plugged in)
 *   "stopper"  stopper servo
 */
public final class RobotConfig {

    public static final String NAME = "Single Shooter";

    private RobotConfig() {}

    public static ShooterModule[] buildShooters(HardwareMap hardwareMap) {
        return new ShooterModule[]{
                new ShooterModule("Shooter",
                        // TODO(hardware): flip if the flywheel spins backward.
                        new Shooter(hardwareMap, "outtake", DcMotorSimple.Direction.FORWARD),
                        new Stopper(hardwareMap, "stopper"),
                        null,   // no turret
                        0, 0),  // centered on the robot
        };
    }
}
