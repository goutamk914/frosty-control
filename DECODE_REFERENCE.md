# DECODE Reference Guide

Reference code and ideas from Team Absolute Zero's **DECODE (2025-2026)** robot
(`RoboticsForYouth/az-decode-pp-quickstart` on GitHub, branch `main`). BioBuzz started as a port of that code,
so when building or changing something here, check this guide for how DECODE did it and what it learned.

DECODE ran **Pedro Pathing 2.0.2**; BioBuzz runs **Pedro 3.0**. Code below is DECODE's, so translate the API
(see [Pedro 2.x → 3.0](#pedro-2x--30-api-mapping)) before reusing it.

Already ported into BioBuzz: `Limelight` (one camera, pipeline switching, alliance-guarded `localize`),
`BallIntakeController` (vision ball chase), turn shaping, aim P + kS (`GoalAim`), stationary-only relocalize,
bulk-read pattern, `PoseStorage`, null-guarded auto cleanup.

---

## 1. DECODE hardware

| Device | Config name | Notes |
|---|---|---|
| Drive | `frontLeft`, `backLeft`, `frontRight`, `backRight` | Left side REVERSE, right FORWARD (in Pedro constants) |
| Shooter | `LShooter`, `RShooter` | Two goBILDA 6000 RPM flywheels, velocity PIDF, R reversed |
| Intake | `intake` | goBILDA 1150 RPM, REVERSE, BRAKE |
| Conveyor | `conveyor` | Carries balls intake → shooter |
| Trigger | `trigger` | 180° servo: HOLD blocks balls, FIRE releases into the shooter |
| Ball counters | `rightCounter`, `leftCounter` | `Rev2mDistanceSensor` (ToF) |
| Odometry | `pinpoint` | goBILDA Pinpoint, 4-bar pods |
| Vision | `limelight` | Limelight 3A (HuskyLens was removed; its code is legacy) |

---

## 2. Patterns every OpMode followed

**Bulk reads.** TeleOp: `MANUAL` caching, `clearBulkCache()` once at the top of each loop. Autos: `AUTO` caching.
```java
List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
// every loop:
for (LynxModule hub : hubs) hub.clearBulkCache();
```
Current reads (`getCurrent`) and I2C sensors (distance sensors, Limelight) are **not** in the bulk read; each one costs a
separate blocking transaction. Read them only when needed, and throttle them.

**Loop order (TeleOp).** Process inputs and issue `setTeleOpDrive(...)` first, then `follower.update()` **last**, so stick
input reaches the motors the same loop. Call `follower.update()` once after `waitForStart()` before the loop (Pedro NPEs if
`setTeleOpDrive` runs before the first `update`).

**Telemetry throttled to 10 Hz** (`telemetryTimer.milliseconds() >= 100`). String formatting every loop slowed the control
loop and hurt path following.

**Loop instrumentation:** an exponential-average and a worst-case loop time in telemetry, so latency changes can be measured.

**`BUILD_MARKER` string** shown on the init screen; bump it on each deploy to confirm the new build is running.

**Per-iteration try/catch in TeleOp** so one bad loop logs (`RobotLog.ee`) instead of killing the OpMode.

**Autos end in a null-guarded `finally`:** stop shooter/intake/conveyor, hold the trigger, save the pose.
```java
} finally {
    if (shooter != null) shooter.stop();
    if (intake != null) intake.stop();
    if (conveyor != null) conveyor.stop();
    if (trigger != null) trigger.hold();
    if (follower != null) PoseStorage.currentPose = follower.getPose();
}
```

**Pose hand-off.** `PoseStorage.currentPose` (static) is set by the auto and read by TeleOp:
`follower.setStartingPose(PoseStorage.currentPose != null ? PoseStorage.currentPose : startPose);`

**Alliance split.** One shared TeleOp class takes `isRed` in its constructor; `RedTeleOp`/`BlueTeleOp` are 3-line
`@TeleOp` subclasses calling `super(true/false)`. Alliance poses live in nested `RedAlliancePos`/`BlueAlliancePos` classes.
Autos were separate Red/Blue files (near-duplicates; a change to one does not reach the other).

---

## 3. Shooter (velocity-controlled flywheels)

Key ideas: firmware velocity PIDF (no per-loop control needed), deduplicated writes, distance → velocity model,
asymmetric "ready" tolerance.

```java
// Setup (per motor)
wheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // flywheels coast
wheel.setVelocityPIDFCoefficients(200.0, 1.5, 0.25, 11.7);       // kP, kI, kD, kF — tuned for TWO motors

// Skip the bus write when the target hasn't changed (start() is called every loop)
public void setVelocity(double velocity) {
    targetVelocity = velocity;
    if (velocity != lastCommandedVelocity) {
        rightWheel.setVelocity(velocity);
        leftWheel.setVelocity(velocity);
        lastCommandedVelocity = velocity;
    }
}
```

Velocities are encoder ticks/sec (6000 RPM motor = 28 ticks/rev, max ≈ 2800).

| Constant | Value | Use |
|---|---|---|
| `CLOSE_RANGE_VELOCITY` | 1105 | Close zone, ≤ 75" from goal |
| `CLOSE_RANGE_FAR_EDGE_VELOCITY` | 965 | Close zone, 75–85" |
| `MID_CLOSE_RANGE_VELOCITY` | 1320 | 85–114" |
| `MID_FAR_RANGE_VELOCITY` | 1360 | > 114" in the close zone |
| `LONG_RANGE_VELOCITY` | 1375 | Far zone |
| Auto `SHOOTER_VELOCITY` | 1400 | Far autos |

**Distance model (preferred, continuous, no zone flip-flop):**
```java
public static final double DIST_CLOSE = 63.75, VEL_CLOSE = 1105;
public static final double DIST_FAR   = 120.0, VEL_FAR   = 1410;
public void setRelativeVelocity(double distanceFromGoal) {
    double v = VEL_CLOSE + (VEL_FAR - VEL_CLOSE) / (DIST_FAR - DIST_CLOSE) * (distanceFromGoal - DIST_CLOSE);
    setVelocity(Math.max(1050, Math.min(1450, v)));   // clamp to the tested envelope
}
```

**Ready to shoot:** within tolerance of the target, looser above than below (e.g. `isReadyToShoot(40, 45)`).
`update()` caches the velocity once per loop; `isReadyToShootCached(...)` uses that cache instead of re-reading encoders.
Only call `shooter.update()` when the value is actually used (aiming/firing) since it costs a hub read.

**Single-shooter note:** with one motor instead of two, re-tune kF/kP and every velocity; one motor spins up slower and sags more per shot.

---

## 4. Intake, conveyor, trigger

**Intake** (`intake`, REVERSE, BRAKE, RUN_WITHOUT_ENCODER): `collect()` 1.0, `eject()` -0.7, `feed()` 1.0.

Ball counting with two ToF sensors, edge-triggered so one ball counts once:
```java
public boolean count() {                     // true once 3 balls are held
    double distance = getDistance();
    if (distance <= 2.5 && !intaking && artifactCount < 3) { artifactCount++; intaking = true; }
    else if (distance > 2.5) intaking = false;
    return artifactCount == 3;
}
```
ToF reads are slow, blocking I2C (tens of ms). DECODE read them **only while collecting**, at most every 30 ms, and
**alternated** the two sensors (one read per poll), caching the min. `getCachedDistance()` for telemetry never touches hardware.

**Conveyor** (`conveyor`, BRAKE): forward 1.0, reverse -0.9 (unjam), slow 0.75. Jam detection: current > 4 A for > 0.5 s.

**Trigger** (`trigger` servo, REVERSE): `HOLD_POSITION = 0.70` blocks, `FIRE_POSITION = 0.60` releases.
`fire()` auto-returns to hold after 0.3 s when `update()` is called each loop.

---

## 5. TeleOp driving and aiming

**Turn shaping:** deadzone + curve + scale, so small stick moves don't overshoot.
```java
TURN_SCALE = 0.4; TURN_EXP = 2.0; TURN_DEADZONE = 0.05; PRECISE_TURN_SCALE = 0.2;
double shapeTurn(double input, double scale) {
    if (Math.abs(input) < TURN_DEADZONE) return 0.0;
    return Math.copySign(Math.pow(Math.abs(input), TURN_EXP), input) * scale;
}
```

**Slew limit** on manual turn (3.0/s, dt clamped to 50 ms; clamp the target to [-1, 1] first to avoid windup).
Do **not** slew-limit the aim controller; that caused overshoot.

**Heading hold:** when the driver isn't turning and no assist owns the drive, hold the last heading with the aim PID
instead of commanding 0 (Pedro treats 0 turn as coast, so the robot yawed while translating).

**Aim PD with static-friction feedforward and derivative on measurement:**
```java
private double pidControl(double current, double target) {
    double err = normalizeAngle(target - current);            // shortest path, [-PI, PI]
    double dt = turnTimer.seconds();
    double rate = dt > 1e-3 ? normalizeAngle(current - lastHeading) / dt : 0.0;
    lastHeading = current; turnTimer.reset();                 // computed every call: no D spike on re-entry
    double deadband = isInCloseZone ? 1.5 : 1.0;              // degrees
    if (Math.abs(Math.toDegrees(err)) <= deadband) return 0.0;
    return err * 0.95 + (-rate * 0.075) + Math.copySign(0.05, err);   // P + D(measured) + kS
}
```
kS = 0.05: below ~0.05 power a mecanum drive doesn't rotate, so P alone stalls short of the target.

**Aiming at the goal (odometry):** bearing from the *predicted* position (current pose minus stick input) to the goal,
plus a driver trim from the right stick (±5° at full deflection). Shooter velocity set from distance while aiming.

**Aiming with the Limelight (Pro V2):** use `limelight.localize(isRed)` (drift-free botpose) and aim at the **true target**,
6" behind the AprilTag along the goal's corner diagonal (45° red, 135° blue); fall back to odometry when no tag:
```java
double axis = Math.toRadians(isRed ? 45.0 : 135.0);
targetPose = new Pose(goal.getX() + 6.0 * Math.cos(axis), goal.getY() + 6.0 * Math.sin(axis), goal.getHeading());
```

**Drive-to-pose assist** (park / close shooting spot, held on a button): P on the field-frame error, **field-centric**
(`robotCentric = false`); passing robot-centric double-rotated the vector.
```java
follower.setTeleOpDrive(clamp(0.75 * (goalX - x)), clamp(0.75 * (goalY - y)), pidControl(heading, goalHeading), false);
```

**Blue headings:** DECODE wrapped blue headings to [0, 2π) (`limitAngleDomain`) and red to [-π, π]. Always compute
errors with `normalizeAngle(target - current)` so the ±180° seam can't cause a long-way turn.

**On-demand relocalize:** arm only after the robot has held still (≤ 1" and ≤ 2° for 300 ms); a mid-motion fix lags and
jumps the pose. Rising-edge button. Rumble: 2 blips = applied, 1 blip = no tag, long buzz = still moving.
Telemetry shows the last correction (before → after, Δ inches = accumulated drift).

**Manual pose resets** on buttons (start pose, homing poses, field-center `(72, 15, 90°)`) with a 2-blip rumble.

**Ball handling flow:**
- Hold to collect (intake + conveyor). At 3 balls: rumble, keep collecting 2 s to seat them, then stop so a 4th can't be
  grabbed (possession penalty). Holding collect overrides.
- Fire: intake + conveyor run; trigger fires during the first 1.0 s or whenever the shooter is ready (or in the close zone);
  resets the ball count.
- Eject: conveyor reverse + intake eject.
- Pre-spin: with ≥ 1 ball and within 18" of a shooting zone, set the distance-matched velocity before the driver fires.

**DECODE TeleOp controls (gamepad1):** left stick drive; right stick X turn; RB collect; RT fire; LB eject; LT aim at goal;
A precise mode off; dpad down turn to 0° + precise on; dpad left drive to close shooting pose; dpad up drive to park;
R3/L3/options/share pose resets. **gamepad2:** Y relocalize; RT return-and-shoot (≥ 2 balls); LT far-side auto-cycle.

**Hold-to-run assists (gamepad2):** while held they own the drivetrain; releasing hands control straight back.
The far cycle was an FSM: `IDLE → TO_COLLECT → COLLECTING (3 balls or 2.5 s) → TO_SHOOT → SETTLE (0.3 s) → AIM (≤ 1.5 s)
→ FIRE (2 s) → TO_COLLECT`. Path phases use `followPath`; aim/fire call `startTeleopDrive()` to turn in place.

---

## 6. Autonomous structure

Each live auto was a standalone `LinearOpMode` with an inline `enum AutoState` and its own poses/paths:
```
INIT → NAVIGATE_TO_SHOOT → SETTLING → SHOOTING → NAVIGATE_TO_COLLECT → COLLECTING
     → NAVIGATE_BACK_TO_SHOOT → SETTLING → SHOOTING → ... → NAVIGATE_TO_PARK → PARKED → COMPLETE
```
- `transitionTo(state)` sets the state and resets `stateTimer`.
- All paths built once in init (`buildPaths()`); nothing computed after START.
- Shooter spun up at START and left running; intake on the whole match.
- Timings (far auto): settle 1.0 s first / 0.3 s after, collect 0.6 s, shoot 2.0 s, aim timeout 2.0 s (shoot anyway).
- Odometry aim before each shot (no vision in autos):
```java
double errDeg = FieldPositions.getHeadingErrorToGoal(pose, isRed);
if (Math.abs(errDeg) < 2.0 || stateTimer.seconds() > 2.0) return true;     // aligned or timed out
follower.setTeleOpDrive(0, 0, FieldPositions.getAimTurnPower(pose, isRed, 0.5), true);
```
- Shot: intake + conveyor (0.95) run; fire once `isReadyToShootCached(40, 45)`; after 2 s, next cycle's collect path or park.
- Cycle selection by `currentCycle` (top row, then bottom rows at y = 15.5 / 20.5 / 25.5, control points pulled off the wall).
- `preselectTeleOp` on every auto so the matching TeleOp is ready.

Far Red reference poses: start `(95, 8, 90°)`, shoot `(92, 16, 69.5°)`, top collect `(129, 40.05, 0°)` via control
`(90, 36.6)`, park `(95, 40, 90°)`. Blue = mirrored (x → 144 − x, heading → 180° − heading).

---

## 7. Field geometry (DECODE)

- Field 144" × 144", Pedro coordinates (origin at a corner).
- Goals: red `(130, 130, 45°)`, blue `(14, 130, 135°)`.
- Launch zones (rule Q77, any part of the robot counts): front triangle `(0,144)-(72,72)-(144,144)`, back triangle
  `(48,0)-(72,24)-(96,0)`, tested with point-in-triangle **or** within `ROBOT_RADIUS` of an edge.
- TeleOp also used fast linear zone checks (robot radius 16"): close = `!(y+r < x || x-r > y || x+r < 144-y)`,
  far = `!(y-r > x-48 || x+r < y+48 || x-r > 96-y)`.
- `getHeadingToGoal = atan2(goal.y - y, goal.x - x)`; `getAimTurnPower = gain * normalize(target - heading)`.

---

## 8. Pedro tuning values (DECODE robot, 12.25 kg)

```java
.forwardZeroPowerAcceleration(-30.89).lateralZeroPowerAcceleration(-75.54)
.translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0.001, 0.05, 0.010)).translationalPIDFSwitch(4)
.secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0.3, 0.001, 0.005, 0.0006))
.headingPIDFCoefficients(new PIDFCoefficients(1.0, 0, 0.1, 0.05))
.secondaryHeadingPIDFCoefficients(new PIDFCoefficients(1.5, 0.001, 0.1, 0.0005))
.drivePIDFCoefficients(new FilteredPIDFCoefficients(0.2, 0.001, 0.0005, 0.6, 0.015)).drivePIDFSwitch(15)
.centripetalScaling(0.0005)
// Mecanum: xVelocity = yVelocity = 73.23; useVoltageCompensation(false) (its per-loop blocking voltage read caused uneven turning)
// Pinpoint: forwardPodY -2.25, strafePodX -5.75, forward FORWARD, strafe REVERSED, goBILDA_4_BAR_POD
// PathConstraints(0.995, 1.0, 0.5, 0.009, 250 ms, braking 1.25, 10, 1)
```
These are a starting point only; BioBuzz is a different robot and must run its own AutoTune.

---

## 9. Pedro 2.x → 3.0 API mapping

| DECODE (2.0.2) | BioBuzz (3.0) |
|---|---|
| `com.pedropathing.geometry.Pose` | `com.pedropathing.math.Pose` |
| `pose.getX() / getY() / getHeading()` | `pose.x() / y() / heading()` |
| `new Pose(x, y, Math.toRadians(h))` | `PoseFactory.degrees().of(x, y, h)` (or radians) |
| `Constants.createFollower(hardwareMap)` | `Constants.create(hardwareMap)` |
| `follower.getPose()` | `follower.pose()` |
| `follower.setStartingPose(p)` / `setPose(p)` | `follower.setPose(p)` |
| `follower.pathBuilder().addPath(new BezierLine(a, b)).setLinearHeadingInterpolation(h1, h2).build()` | `Paths.line(a, b).linear(a, b)` |
| `new BezierCurve(a, control, b)` | `Paths.curve(a, control, b)` |
| `.setConstantHeadingInterpolation(h)` | `.constant(h)` |
| `follower.followPath(path, true)` | `follower.follow(path)` |
| `follower.isBusy()` | `follower.following()` |
| `follower.startTeleopDrive(true)` + `setTeleOpDrive(fwd, strafe, turn, robotCentric)` | `follower.manual(fwd, strafe, turn)` (robot-centric, + turn = CCW) |
| `follower.holdPoint(p)` | `follower.hold(p)` |

---

## 10. Lessons learned

- A raw stick → turn command overshoots; shape it (curve + scale + deadzone).
- P-only aiming stalls short; add kS. Use derivative on the measured heading, not on the error.
- Never trust a vision fix taken while moving; require the robot to be still.
- Guard Limelight results: `isValid()` can be true with no fiducials or a null botpose. Accept only our goal's tag
  (24 red / 20 blue in DECODE) so the opponent's tag can't reset the pose.
- Distance-based velocity beats zone presets: no jump when odometry jitters across a zone edge.
- Blocking I2C reads (ToF sensors, voltage) are the main loop-time killers; gate and throttle them.
- Init exceptions (bad config name) surface as an NPE in `finally` unless cleanup is null-guarded.
- Limelight web UI (http://limelight.local:5801 over USB-C) didn't connect reliably from a Mac; use Windows.
- `adb protocol fault: failed to read stat response` on deploy is a flaky connection: `adb kill-server && adb start-server`, retry.
