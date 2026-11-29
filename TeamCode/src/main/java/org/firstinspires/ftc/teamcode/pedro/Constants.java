package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3.0 constants for Team Absolute Zero - BioBuzz 2026-2027.
 *
 * Structure is complete; every value marked TODO must be filled in from the AutoTune
 * tuners (http://192.168.43.1:10158 while connected to the Robot Controller, see Tuning.java).
 * Each tuner prints a code block at the end — copy the values from it into the matching
 * config below. Run them in this order:
 *   1. Mecanum Tuner   -> drivetrainConfig
 *   2. Pinpoint Tuner  -> localizerConfig
 *   3. Foresight Tuner -> foresightConfig
 *   4. Tests           -> verify everything together
 *
 * Assumes a mecanum drivetrain with a goBILDA Pinpoint. If the robot uses a different
 * localizer (OTOS, OctoQuad, 2/3-wheel), swap PinpointConfig/PinpointLocalizer for the
 * matching classes in com.pedropathing.revhub.localizers and use that tuner instead.
 *
 * Docs: https://pedropathing.com/docs/pathing/tuning
 */
public class Constants {

    // ===== DRIVETRAIN (Mecanum Tuner) =====
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                // Hardware config names — must match the Driver Station robot configuration
                c.frontLeftName.set("frontLeft");
                c.backLeftName.set("backLeft");
                c.frontRightName.set("frontRight");
                c.backRightName.set("backRight");

                // Matches qual1main.java, whose driving was confirmed correct on the robot
                // (it sets FL F, BL R, FR F, BR R and then negates FR/BR power). Confirm with
                // the Mecanum Tuner.
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

                c.manualBrakeMode.set(true);
            }
    );

    // ===== LOCALIZER (Pinpoint Tuner) =====
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // TODO: confirm pod type

                // TODO: set from Pinpoint Tuner (inches)
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);

                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    // ===== PATH FOLLOWING (Foresight Tuner) =====
    // All TODO values come from the Foresight Tuner. Leaving them at 0 means the follower
    // applies no correction, so the robot will NOT follow paths until these are tuned.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // TODO: translational gains
                Controller primaryTranslationalForward = Controller.proportional(0.0);
                Controller secondaryTranslationalForward = Controller.proportional(0.0);
                Controller primaryTranslationalLateral = Controller.proportional(0.0);
                Controller secondaryTranslationalLateral = Controller.proportional(0.0);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                // TODO: coast / brake feedforward
                c.coast.set(Controller.proportionalFeedforward(0.0));
                c.brake.set(Controller.proportionalFeedforward(0.0));

                // TODO: heading
                c.headingFeedback.set(Controller.proportional(0.0));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0, 0.0));

                // TODO: braking (forward, strafe)
                c.linearBrakeCoefficients.set(Matrix.diag(0.0, 0.0));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0, 0.0));

                // TODO: velocity / deceleration (in/s, in/s^2)
                c.maxAchievableForwardVelocity.set(0.0);
                c.maxAchievableStrafeVelocity.set(0.0);
                c.naturalForwardDeceleration.set(0.0);
                c.naturalStrafeDeceleration.set(0.0);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
