# Double Shooter (no turret)

One of four BioBuzz robot code sets. They share **everything** except `RobotConfig.java`, which lists the robot's shooters:

| Set | Folder | Driver Hub prefix / group | Shooters |
|---|---|---|---|
| Single shooter, no turret (the qual1main.java robot) | `singleshooter/` | `1S` / Single Shooter | 1 fixed flywheel; robot turns to aim |
| Double shooter, no turret | `doubleshooter/` | `2S` / Double Shooter | 2 fixed flywheels side by side; robot turns to aim |
| Single shooter with turret | `singleturret/` | `1T` / Single Turret | 1 flywheel on a turret |
| Double shooter, double turret | `doubleturret/` | `2T` / Double Turret | 2 flywheels, each on its own turret |

**Change shared behavior in all four folders the same way** (the files are identical apart from package names).

## The same on every robot

- **Driver controls** — qual1main.java's sticks and buttons, driven through Pedro 3.0 (`teleop/BioBuzzTeleOp.java`):
  left stick drive/strafe, right stick X turn, X precise, RB collect, RT feed (intake only), B open stoppers, LB eject, LT turn onto the goal,
  A (hold) Limelight ball chase. Gamepad 2: Y relocalize (robot still), B turrets on/off, dpad ±ball count, back auto-stop.
- **Intake** (`subsystems/Intake.java`) — `intake` motor + `leftServo`/`rightServo` CR servos spinning inward (qual1main's
  directions and 500–2500 µs range). Ball-count sensors `entrySensor`/`exitSensor` are optional.
- **Ramp** (`subsystems/Ramp.java`) — `ramp` motor carries balls up to the shooters.
- **A stopper before every shooter** (`subsystems/Stopper.java`) — DECODE's Trigger code. In `ShooterModule`, each
  stopper opens **only when its own flywheel is at speed and its own turret is on target**; otherwise it holds the ball.
- **Limelight** (`subsystems/Limelight.java`, `limelight`, centered on the robot) — AprilTags on pipeline 0, balls on 1.
  Aiming uses the Limelight's goal-tag pose when the tag is visible (drift-free) and odometry otherwise; gamepad 2 Y snaps
  odometry to it while the robot is still.
- **Autos** — the 9 BioBuzz routes (Pedro 3.0). Every flywheel spins the whole route. `SHOOT_AT` (one entry per point,
  all `true`) makes the robot shoot for `SHOOT_TIME` at each point:
  - with turrets, the turrets aim themselves and the robot shoots where it stopped;
  - without a turret, the robot first drives `approachPath()`: a short straight line (`APPROACH_DISTANCE`, 8 in) toward
    the hive that ends facing it (turning up to 180° on the way), then shoots once aimed (or after `AIM_TIMEOUT`).
- **Tests** — `Scorer Test` (every flywheel, turret, stopper and the ramp, no driving) and `Stopper Test` (DECODE's
  Blocker Test, per stopper), plus the BioBuzz intake/Limelight/drive tests.

## How aiming works (`subsystems/ShooterModule.java`)

Every shooter aims at the same field point, the alliance goal (`FieldPositions.goal`). Each `ShooterModule` knows where
it sits on the robot (`forward`, `left` inches from center), computes **its own** field position, and turns its turret to
the bearing from there to the goal. Flywheel speed comes from that shooter's own distance. That's what lets two turrets
side by side both hit the same spot: one is closer to the hive than the other, so they need slightly different angles.

## This robot

- `leftShooter` / `rightShooter` — two flywheel motors, fixed to the robot side by side.
- `leftStopper` / `rightStopper` — one stopper servo per shooter.
- `RobotConfig.SHOOTER_SPACING` = 5.5 in between the shooter centers. Measure it: each flywheel's speed comes from its own distance to the hive.
- No turret: same as Single Shooter. Hold **LT** in TeleOp to turn onto the goal before shooting; the autos use the approach path.
  The Limelight still relocalizes and chases balls, but nothing on this robot turns to track the goal by itself.
- **Motor ports:** 4 drive + intake + ramp + 2 flywheels = 8, exactly a Control Hub + one Expansion Hub.

## Before running

1. **Robot configuration:** `frontLeft`, `backLeft`, `frontRight`, `backRight`, `pinpoint`, `intake`, `leftServo`, `rightServo`,
   `ramp`, `limelight`, plus this robot's shooter names above.
2. **Turrets** (if any) must face straight ahead at INIT — the encoder zeroes there.
3. **Scorer Test:** check every direction; measure `Turret.TICKS_PER_DEGREE` and the travel limits; tune the flywheel PIDF
   (DECODE's values were for a two-motor flywheel).
4. **Stopper Test:** find `HOLD_POSITION` / `FIRE_POSITION`.
5. **Field:** `FieldPositions` goal (hive) pose and goal tag IDs are placeholders — aiming is only as good as they are.
6. **Autos:** set `SHOOT_AT` to `false` at points that should only collect.
