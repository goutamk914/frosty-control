package org.firstinspires.ftc.teamcode.frosty.hw;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter;
import org.firstinspires.ftc.teamcode.frosty.core.ActuatorArbiter.Actuator;
import org.firstinspires.ftc.teamcode.frosty.log.EventLog;
import org.firstinspires.ftc.teamcode.frosty.log.LogEvent;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Frosty's mechanisms, configured EXACTLY like qual1main.java ("qual1main TeleOp", the working
 * competition TeleOp): same names, directions, brake modes, CR-servo pulse range, open-loop
 * flywheel, the same Stopper class. So the new OpModes drive and shoot the way the drivers
 * already know.
 * <p>
 * Every command takes an owner and is IGNORED (and logged once) unless that owner holds the
 * actuator in the {@link ActuatorArbiter}. {@link #stopAll()} is the one exception: it is the
 * OpMode's safety stop and bypasses ownership.
 * <p>
 * Reads use MANUAL bulk caching: call {@link #clearBulkCache()} once at the top of each loop.
 */
public final class FrostyHardware {

    public enum IntakeMode { OFF, COLLECT, EJECT }

    // Same values as qual1main.java
    public static final double COLLECT_POWER = 1.0;
    public static final double EJECT_POWER = 0.7;
    public static final double SERVO_POWER = 1.0;
    private static final PwmControl.PwmRange SERVO_PWM_RANGE = new PwmControl.PwmRange(500, 2500);

    private final List<LynxModule> hubs;
    private final DcMotor frontLeft, backLeft, frontRight, backRight, intake;
    private final DcMotorEx outtake;
    private final CRServo leftServo, rightServo;
    private final Stopper stopper;
    private final ActuatorArbiter arb;
    private final EventLog log;
    private final Set<String> deniedLogged = new HashSet<>();

    private double fwd = 0, strafe = 0, turn = 0;
    private boolean stopperOpen = false;

    public FrostyHardware(HardwareMap hm, ActuatorArbiter arbiter, EventLog log) {
        this.arb = arbiter;
        this.log = log;
        hubs = hm.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        frontLeft = hm.get(DcMotor.class, "frontLeft");
        backLeft = hm.get(DcMotor.class, "backLeft");
        frontRight = hm.get(DcMotor.class, "frontRight");
        backRight = hm.get(DcMotor.class, "backRight");
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intake = hm.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtake = hm.get(DcMotorEx.class, "outtake");
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // open loop; encoder is still read

        leftServo = hm.get(CRServo.class, "leftServo");
        rightServo = hm.get(CRServo.class, "rightServo");
        leftServo.setDirection(DcMotorSimple.Direction.FORWARD);
        rightServo.setDirection(DcMotorSimple.Direction.REVERSE);
        for (CRServo s : new CRServo[]{leftServo, rightServo})
            if (s instanceof CRServoImplEx) ((CRServoImplEx) s).setPwmRange(SERVO_PWM_RANGE);

        stopper = new Stopper(hm);   // starts in HOLD
    }

    public void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    // ------------------------------------------------------------ drive

    /** Forward (+) and left (+) power, robot-centric, from the translation owner. */
    public void setTranslation(String owner, double forward, double left) {
        if (!allowed(Actuator.DRIVE_TRANSLATION, owner)) return;
        fwd = forward;
        strafe = left;
    }

    /** CCW (+) turn power from the rotation owner. */
    public void setRotation(String owner, double ccw) {
        if (!allowed(Actuator.DRIVE_ROTATION, owner)) return;
        turn = ccw;
    }

    /**
     * Send this loop's drive command: qual1main's mecanum mixing. qual1main uses stick X
     * (right +) for strafe and right-stick X (right +) for turn, so convert from our +left/+CCW.
     */
    public void applyDrive() {
        double drive = fwd, s = -strafe, t = -turn;
        double fl = drive + s + t, bl = drive - s + t, fr = drive - s - t, br = drive + s - t;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(-fr / max);   // qual1main negates FR/BR power after setting directions
        backRight.setPower(-br / max);
    }

    // ------------------------------------------------------------ mechanisms

    public void setIntake(String owner, IntakeMode mode) {
        if (!allowed(Actuator.INTAKE, owner)) return;
        double motor = mode == IntakeMode.COLLECT ? COLLECT_POWER : mode == IntakeMode.EJECT ? -EJECT_POWER : 0;
        double servo = mode == IntakeMode.COLLECT ? SERVO_POWER : mode == IntakeMode.EJECT ? -SERVO_POWER : 0;
        intake.setPower(motor);
        leftServo.setPower(servo);
        rightServo.setPower(servo);
    }

    public void setStopperOpen(String owner, boolean open) {
        if (!allowed(Actuator.STOPPER, owner)) return;
        if (open) stopper.shoot(); else stopper.hold();
        stopperOpen = open;
    }

    public void setFlywheelPower(String owner, double power) {
        if (!allowed(Actuator.FLYWHEEL, owner)) return;
        outtake.setPower(power);
    }

    /** Measured flywheel speed, encoder ticks per second (bulk-cached). */
    public double flywheelVelocity() {
        return outtake.getVelocity();
    }

    public boolean stopperOpen() { return stopperOpen; }

    /** Safety stop: everything off, stopper closed. Bypasses ownership on purpose. */
    public void stopAll() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        leftServo.setPower(0);
        rightServo.setPower(0);
        outtake.setPower(0);
        stopper.hold();
        stopperOpen = false;
    }

    private boolean allowed(Actuator a, String owner) {
        if (arb.isOwner(a, owner)) return true;
        String key = a + "/" + owner;
        if (deniedLogged.add(key)) {
            log.emit(LogEvent.of("command_denied", System.nanoTime()).put("actuator", a.name())
                    .put("caller", owner).put("owner", arb.ownerOf(a)));
        }
        return false;
    }
}
