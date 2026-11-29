package org.firstinspires.ftc.teamcode.singleshooter.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Spins one drive motor at a time to check wiring and config names (replaces DECODE's
 * four per-motor test OpModes). Hold a button; the matching wheel should spin forward.
 *
 *   Y front left   B front right   X back left   A back right
 */
@TeleOp(name = "1S Drive Motor Test", group = "Single Shooter")
public class DriveMotorTest extends LinearOpMode {
    private static final double POWER = 0.4;

    @Override
    public void runOpMode() {
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        waitForStart();
        while (opModeIsActive()) {
            frontLeft.setPower(gamepad1.y ? POWER : 0);
            frontRight.setPower(gamepad1.b ? POWER : 0);
            backLeft.setPower(gamepad1.x ? POWER : 0);
            backRight.setPower(gamepad1.a ? POWER : 0);

            telemetry.addLine("Y=FL  B=FR  X=BL  A=BR");
            telemetry.addData("FL / FR ticks", "%d / %d", frontLeft.getCurrentPosition(), frontRight.getCurrentPosition());
            telemetry.addData("BL / BR ticks", "%d / %d", backLeft.getCurrentPosition(), backRight.getCurrentPosition());
            telemetry.update();
        }
    }
}
