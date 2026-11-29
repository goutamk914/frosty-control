package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;

import java.util.List;

/**
 * Plain mecanum TeleOp: no Pedro, no Limelight. Drive math is the Basic Mecanum Drive;
 * intake controls follow BioBuzzTeleOp. The outtake runs the whole match.
 *
 * HARDWARE (names in the robot configuration)
 *   frontLeft, backLeft, frontRight, backRight   drive motors
 *   intake                                        intake motor
 *   outtake                                       outtake motor
 *   leftServo, rightServo                         continuous-rotation servos, both spin inward
 *   stopper                                       standard servo: HOLD blocks balls, FIRE lets them out
 *
 * GAMEPAD 1 (driver)
 *   left stick         drive forward/back (Y) and strafe (X), robot-centric
 *   right stick X      turn
 *   right bumper       press = intake ON (motor + both servos inward), press again = OFF.
 *                      Leave it on to hold the balls in and to feed them while shooting.
 *   left bumper (hold) eject (intake motor + both servos outward); turns the intake toggle off
 *   B (hold)           open the stopper (FIRE); release = back to HOLD. Intake keeps its state
 *   X                  toggle precise (slow) mode
 *
 * Telemetry goes to both the Driver Station and Panels (http://192.168.43.1:8001).
 *
 * The outtake motor starts at OUTTAKE_POWER when the match starts and never stops until the end.
 */
@TeleOp(name = "qual1main TeleOp", group = "Competition")
public class qual1main extends LinearOpMode {

    // ===== DRIVER FEEL (safe to tune on the field) =====
    private static final double PRECISE_SCALE = 0.35;

    // ===== MECHANISM POWERS =====
    private static final double COLLECT_POWER = 1.0;
    private static final double EJECT_POWER = 0.7;
    /** Tuned on the robot (via OnBot Java, Nov 2). */
    private static final double OUTTAKE_POWER = 0.56;
    /** setPower() tops out at 1.0, so extra servo speed comes from SERVO_PWM_RANGE below. */
    private static final double SERVO_POWER = 1.0;
    /**
     * Pulse range for the CR servos. The SDK default is 600-2400 us, which never reaches
     * full speed on most servos; 500-2500 us gives full speed at power 1.0.
     */
    private static final PwmControl.PwmRange SERVO_PWM_RANGE = new PwmControl.PwmRange(500, 2500);

    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private DcMotor intake;
    private DcMotorEx outtake;
    private CRServo leftServo, rightServo;
    private Stopper stopper;

    private boolean precise = false, prevX;
    /** Intake on/off, toggled by the right bumper. */
    private boolean intakeOn = false, prevRB;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();

    // ===== OUTTAKE SELF-CHECK (result shown on the Driver Hub as "Outtake check") =====
    /** Below this current the motor is drawing nothing: no electrical connection. */
    private static final double NO_CURRENT_A = 0.15;
    /** Above this with no encoder movement the motor is stalled against something. */
    private static final double STALL_CURRENT_A = 3.0;
    /** Encoder ticks per 0.5 s that count as "turning". */
    private static final int MOVING_TICKS = 20;
    private final ElapsedTime checkTimer = new ElapsedTime();
    private int lastOuttakePos = 0;
    private String outtakeCheck = "checking...";
    private double avgLoopMs = 0;

    @Override
    public void runOpMode() {
        // Every telemetry line below now shows on the Driver Station AND in Panels.
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // One bulk read per loop: MANUAL caching, cleared at the top of each loop.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        // Pushing the left stick forward made the robot strafe, so backLeft and frontRight
        // were spinning the wrong way. If it now drives BACKWARD on stick-forward, flip all four.
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Plain power control: a mode left over from another OpMode (e.g. RUN_TO_POSITION)
        // would otherwise keep setPower() from spinning the motor.
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // The servos face each other, so one is reversed: positive power = both spin inward.
        leftServo = hardwareMap.get(CRServo.class, "leftServo");
        rightServo = hardwareMap.get(CRServo.class, "rightServo");
        leftServo.setDirection(DcMotorSimple.Direction.FORWARD);
        rightServo.setDirection(DcMotorSimple.Direction.REVERSE);
        for (CRServo servo : new CRServo[]{leftServo, rightServo})
            if (servo instanceof CRServoImplEx)
                ((CRServoImplEx) servo).setPwmRange(SERVO_PWM_RANGE);

        // Servo only (no Intake object): qual1main runs its own intake + servos below.
        // Starts in HOLD. Positions/direction are tuned in Stopper (use StopperTest).
        stopper = new Stopper(hardwareMap);

        telemetry.addLine("qual1main TeleOp ready");
        telemetry.addData("Outtake is on", outtake.getConnectionInfo());
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        loopTimer.reset();
        checkTimer.reset();
        lastOuttakePos = outtake.getCurrentPosition();
        while (opModeIsActive()) {
            for (LynxModule hub : hubs)
                hub.clearBulkCache();
            double dt = loopTimer.seconds();
            loopTimer.reset();
            avgLoopMs = 0.9 * avgLoopMs + 0.1 * dt * 1000;

            // Outtake runs continuously for the whole match (re-sent every loop).
            outtake.setPower(OUTTAKE_POWER);
            drive();
            handleIntake();
            handleStopper();
            checkOuttake();
            sendTelemetry();
            logOuttake();
        }

        setDrivePowers(0, 0, 0, 0);
        intake.setPower(0);
        outtake.setPower(0);
        setServos(0);
        stopper.hold();
    }

    private void drive() {
        if (gamepad1.x && !prevX)
            precise = !precise;
        prevX = gamepad1.x;
        double scale = precise ? PRECISE_SCALE : 1.0;

        double drive  = -gamepad1.left_stick_y * scale;  // Note: Negate Y if pushing up is negative
        double strafe =  gamepad1.left_stick_x * scale;
        double turn   =  gamepad1.right_stick_x * scale;

        // Mix the inputs for each motor
        double frontLeftPower  = drive + strafe + turn;
        double backLeftPower   = drive - strafe + turn;
        double frontRightPower = drive - strafe - turn;
        double backRightPower  = drive + strafe - turn;

        // Keep the ratios when any wheel would exceed full power.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))));
        setDrivePowers(frontLeftPower / max, backLeftPower / max, frontRightPower / max, backRightPower / max);
    }

    private void handleIntake() {
        // Right bumper toggles the intake on/off (on press, not while held).
        if (gamepad1.right_bumper && !prevRB)
            intakeOn = !intakeOn;
        prevRB = gamepad1.right_bumper;

        if (gamepad1.left_bumper) {
            intakeOn = false;   // ejecting cancels the toggle, so it doesn't pull balls back in after
            intake.setPower(-EJECT_POWER);
            setServos(-SERVO_POWER);
        } else if (intakeOn) {
            intake.setPower(COLLECT_POWER);
            setServos(SERVO_POWER);
        } else {
            intake.setPower(0);
            setServos(0);
        }
    }

    /** Stopper servo on its own button (B), independent of the intake. */
    private void handleStopper() {
        if (gamepad1.b)
            stopper.shoot();   // servo only: this Stopper has no Intake, so nothing else moves
        else
            stopper.hold();
    }

    private void setDrivePowers(double fl, double bl, double fr, double br) {
        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(-fr);
        backRight.setPower(-br);
    }

    private void setServos(double power) {
        leftServo.setPower(power);
        rightServo.setPower(power);
    }

    /**
     * Every 0.5 s, compares the outtake's current draw and encoder movement to tell
     * which part is failing. Power is OUTTAKE_POWER the whole time, so:
     *   ~0 A                    nothing is electrically connected (port / cable / motor wires)
     *   current + encoder moves the motor turns; the problem is past it (gear, belt, set screw)
     *   high current, no motion the motor is stalled (jam, or something binding)
     *   some current, no motion the encoder cable is probably unplugged; look at the motor
     */
    private void checkOuttake() {
        if (checkTimer.seconds() < 0.5)
            return;
        checkTimer.reset();
        int pos = outtake.getCurrentPosition();
        int moved = Math.abs(pos - lastOuttakePos);
        lastOuttakePos = pos;
        double amps = outtake.getCurrent(CurrentUnit.AMPS);

        if (amps < NO_CURRENT_A)
            outtakeCheck = "NO CURRENT - nothing connected on " + outtake.getConnectionInfo()
                    + ". Check the motor cable at both ends, or try another port.";
        else if (moved >= MOVING_TICKS)
            outtakeCheck = "MOTOR SPINNING - problem is mechanical past the motor (gears, belt, set screw).";
        else if (amps >= STALL_CURRENT_A)
            outtakeCheck = "STALLED - motor has power but can't turn. Something is jammed or binding.";
        else
            outtakeCheck = "POWERED, NO ENCODER - encoder cable may be unplugged. Look: is the motor turning?";
    }

    /** Writes outtake diagnostics to the robot log twice a second (readable over adb afterwards). */
    private void logOuttake() {
        if (logTimer.seconds() < 0.5)
            return;
        logTimer.reset();
        RobotLog.ii("Qual1mainOuttake", "check=[%s] power=%.2f mode=%s current=%.2fA pos=%d vel=%.0f | intake current=%.2fA",
                outtakeCheck, outtake.getPower(), outtake.getMode(), outtake.getCurrent(CurrentUnit.AMPS),
                outtake.getCurrentPosition(), outtake.getVelocity(),
                ((DcMotorEx) intake).getCurrent(CurrentUnit.AMPS));
    }

    private void sendTelemetry() {
        telemetry.addData("Outtake check", outtakeCheck);
        telemetry.addData("Mode", precise ? "precise" : "normal");
        telemetry.addData("Intake toggle", intakeOn ? "ON (RB to stop)" : "off (RB to start)");
        telemetry.addData("Intake", "%.2f", intake.getPower());
        // If power is set but current stays near 0 A, nothing is plugged into this port:
        // the motor is on a different port than "outtake" in the robot configuration.
        telemetry.addData("Outtake", "%.2f  (%s)", outtake.getPower(), outtake.getMode());
        telemetry.addData("Outtake port", outtake.getConnectionInfo());
        telemetry.addData("Outtake current", "%.2f A", outtake.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Servos", "%.2f", leftServo.getPower());
        telemetry.addData("Stopper", stopper.getTelemetry());
        telemetry.addData("Loop", "%.1f ms", avgLoopMs);
        telemetry.update();
    }
}