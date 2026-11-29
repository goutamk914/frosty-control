# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

FTC Robot Controller for Team Absolute Zero — BioBuzz (2026-2027) season. Built on **FTC SDK 12.0** with **Pedro Pathing 3.0** for path following and **Panels** for dashboard/telemetry. Started from the official [Pedro Pathing Quickstart](https://github.com/Pedro-Pathing/Quickstart) (which tracks the FIRST `FtcRobotController` history).

## DECODE reference

**Read `DECODE_REFERENCE.md` before building or changing robot code.** It holds the reference code and lessons from last season's DECODE robot (shooter, intake, TeleOp aiming, auto structure, Pedro 2.x → 3.0 mapping). The DECODE repo itself is on GitHub (`RoboticsForYouth/az-decode-pp-quickstart`), not checked out here.

## Build Commands

```bash
# Set environment (Android Studio's bundled JDK 21 works)
export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
export ANDROID_HOME=~/Library/Android/sdk

./gradlew assembleDebug   # Build the APK
./deploy.sh               # Deploy: build, copy APK to the hub, install, start the app (use this, not installDebug)
./deploy.sh --no-build    # Install the already-built APK
./gradlew clean

# JUnit (pure-Java logic only; no hardware)
./gradlew :TeamCode:testDebugUnitTest
./gradlew :TeamCode:testDebugUnitTest --tests 'org.firstinspires.ftc.teamcode.BallCounterTest'   # one class
```

Every deploy is a full APK install via `./deploy.sh`. It pushes the APK then runs `pm install` on the hub, because `installDebug`/`adb install` stream the APK and our Control Hub drops off USB every time. Set `ANDROID_SERIAL` if both USB and Wi-Fi are connected. After deploying, restart the Robot Controller app (or power-cycle the hub) and re-select the OpMode. Sloth was removed because its hot-reload crashed the app when code arrived while an OpMode was initialized, and its boot-time class scan made the app ANR on cold starts. Pedro's tuner still pulls in the Sinister library from `repo.dairy.foundation`.

Troubleshooting deploy:
- **`adb protocol fault: failed to read stat response`** — flaky adb connection, not a code error. Run `adb kill-server && adb start-server`, check `adb devices`, and retry.
- If `compileDebugJavaWithJavac` passed, a deploy failure is a transfer issue only. USB drops mid-install usually mean the hub isn't on 12 V battery power; Wi-Fi (`adb connect 192.168.43.1:5555`) is the fallback.
- `INSTALL_FAILED_UPDATE_INCOMPATIBLE` (signatures do not match): the hub has an app signed elsewhere. `adb uninstall com.qualcomm.ftcrobotcontroller`, then install. Robot configurations in `/sdcard/FIRST` survive.

## Project Structure

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── pedro/
│   ├── Constants.java        # Pedro 3.0 configs (Mecanum + Pinpoint + Foresight) and create() — tuned values are TODO placeholders
│   ├── Tuning.java           # Registers AutoTune procedures (@Tuner): Mecanum, Pinpoint, Foresight, Tests
│   └── procedures/           # Pedro AutoTune procedures (Pinpoint, OTOS, OctoQuad, 2/3-wheel, Mecanum, Foresight, Tests)
├── subsystems/
│   ├── Intake.java           # Intake motor + entry/exit distance sensors; auto-stops at 4 balls
│   ├── BallCounter.java      # Pure counting logic (hysteresis, direction-aware) — unit tested
│   ├── Limelight.java        # One Limelight: pipeline 0 AprilTags, pipeline 1 balls (switches, like DECODE)
│   ├── BallIntakeController.java # Vision ball chase: steer→blind-drive→catch, repeat until 4; geofenced
│   ├── GoalAim.java          # Turn-to-goal power: AprilTag tx, odometry fallback, P + kS
│   └── Stopper.java          # Scoring: "stopper" servo (HOLD/FIRE) + intake feed; shoot() / hold()
├── auto/
│   ├── RedLeftAuto.java / BlueLeftAuto.java  # Fixed Pedro route: 4 paths, 2 s hold at each point, then park (15.3, 105.9); Blue = mirrored copy
│   ├── RedMiddleAuto.java / BlueMiddleAuto.java  # Same structure, middle route
│   ├── RedRightAuto.java / BlueRightAuto.java    # Same structure, right route
│   ├── RedLeftLime1.java / BlueLeftLime1.java    # Left route, Limelight ball search until full, then park
│   ├── BlueLeftLeft.java     # Blue Left Left: 5 paths as drawn (low-X side), Limelight ball search, park (15.3, 105.9)
│   └── RedRightPaths.java    # Red Right poses/paths as drawn (reference; RedRightAuto is what runs)
├── teleop/
│   ├── BioBuzzTeleOp.java    # Shared TeleOp (controls listed in its Javadoc)
│   └── RedTeleOp.java / BlueTeleOp.java
├── tests/                    # IntakeTest, BallIntakeTest, LimelightTest, DriveMotorTest, StopperTest
├── singleshooter/ doubleshooter/ singleturret/ doubleturret/   # Four robot code sets (1 fixed shooter / 2 fixed shooters / 1 turret shooter / 2 turret shooters).
│                             # Identical except RobotConfig.java; see any of their README.md. OpModes prefixed 1S / 2S / 1T / 2T.
├── qual1main.java            # "Diddy TeleOp" (class qual1main, was Diddy.java): standalone plain-mecanum TeleOp (no Pedro/Limelight) for the current physical robot
├── FieldPositions.java       # Field poses (written for BLUE, mirrored for red), tag IDs, collect bounds
├── AlignmentCalculator.java  # Heading math (from DECODE) — unit tested
└── PoseStorage.java          # Static singleton: persists pose between Auto → TeleOp
TeamCode/src/test/            # JUnit: AlignmentCalculator(+Table), BallCounter — top-level copies only, not the robot sets'
```

**FtcRobotController/** — Core FTC SDK (do not modify).

Local-only, gitignored, never push: `**/diddy2.java` and `backups/`.

## Architecture

- **Loop order** in every OpMode: `limelight.update()` → `intake.update()` → logic (issues `follower.manual(...)` / `follow(...)`) → `follower.update()`. The Limelight and intake are updated exactly once per loop by the OpMode, never by the controllers.
- **One Limelight, pipeline switching (same setup as DECODE).** `new Limelight(hardwareMap)` (`"limelight"`) starts on pipeline 0 (AprilTags); `useBallPipeline()` switches to pipeline 1 (neural detector) and `useAprilTagPipeline()` switches back. `BallIntakeController.begin()/end()` do this switch. `localize(isRed)` only accepts a fix while our goal tag is in view. Frames from the wrong pipeline or older than 150 ms are dropped.
- **Ball count** comes from the two intake sensors (`BallCounter`): entry sensor +1 while pulling in / −1 while ejecting, exit sensor −1 when a ball fully leaves. `MAX_BALLS = 4`.
- **Autos are fixed Pedro routes** (Left/Middle/Right × Red/Blue): poses and paths built once in init, each path followed in turn with a `POINT_WAIT` (2 s) hold at its end point, then a straight drive to the park spot (red (15.3, 105.9), blue mirrored). Each loop checks whether the time left is just enough to reach park, and parks early if so. Blue files are mirrored copies of red: X = 144 − X, heading = 180 − heading. Check turn direction on any exactly-180° heading change — `linear()` picks the same direction on both alliances (see `BlueMiddleAuto.path4`).
- **Lime 1 autos** add a Limelight ball search (`BallIntakeController`, geofenced by `SEARCH_BOUNDS`) after the route, then park.
- **Scoring (main TeleOp)**: holding **B** opens the stopper (`Stopper.shoot()`, servo only); releasing calls `hold()`. **Right trigger only runs the intake** (`intake.feed()`), never the stopper — same in Diddy and the robot-set TeleOps (B = `Scorer.openStoppers()`). No shooter/at-speed gating in the main TeleOp — that lives in the robot sets' `Scorer`.
- **Robot sets are full forks, not libraries.** `singleshooter/`, `doubleshooter/`, `singleturret/`, `doubleturret/` each carry their own copy of every subsystem, auto, TeleOp and test (extended with `Ramp`, `Stopper`, `Shooter`, `Turret`, `ShooterModule`, `Scorer`, and a two-CR-servo `Intake`); only `pedro/Constants` is shared. The four sets differ only in package name, OpMode name prefix and `RobotConfig.java`, so **apply any shared change to all four identically**. They do not import the top-level `subsystems/` — a fix there does not reach them (and vice versa).
- **Pedro 3.0 drive conventions**: `follower.manual(forward, strafe, turn)` is robot-centric, positive turn = CCW. Use `follower.following()` (not `isBusy()`) to tell if a path is still running.

## Hardware Configuration Names

| Device | Config name |
|---|---|
| Drive motors | `frontLeft`, `backLeft`, `frontRight`, `backRight` |
| Odometry | `pinpoint` |
| Intake motor | `intake` |
| Ball sensors (DistanceSensor: REV 2m ToF or Color V3) | `entrySensor`, `exitSensor` |
| Limelight | `limelight` (pipeline 0 AprilTags, pipeline 1 balls) |
| Stopper (standard servo) | `stopper` |
| Robot sets (singleshooter/doubleshooter/singleturret/doubleturret) | `intake`, `leftServo`, `rightServo`, `ramp`, `limelight` + shooters from each set's `RobotConfig.java` |

## Before the robot runs (TODO markers in code)

1. Pedro tuning → `pedro/Constants.java` (paths do nothing until Foresight is tuned).
2. `FieldPositions`: real poses, goal AprilTag IDs (currently -1 = any tag), collect bounds, confirm the field is mirrored across x = 72.
3. Limelight pipelines + field map + camera mounting offsets; verify `localize()` with `LimelightTest`.
4. `BallCounter.TRIGGER_IN/RELEASE_IN` from `IntakeTest`; intake motor direction in `Intake`; `Stopper.HOLD_POSITION/FIRE_POSITION` and servo direction from `StopperTest`.
5. Ball chase: `STEER_SIGN`, `CLOSE_AREA_PCT`/`CLOSE_TY_DEG` from `BallIntakeController`, using `BallIntakeTest`.
6. Autos: `PRELOAD_BALLS` per game manual, `PARK_SPEED` once Pedro is tuned, `SEARCH_BOUNDS` in the Lime 1 autos, and confirm the park spot against the BioBuzz field drawing.

## Pedro Pathing 3.0 notes

Pedro 3.0 is a breaking change from 2.x (used in DECODE) — DECODE code does not port directly:
- `Pose` moved to `com.pedropathing.math.Pose` (was `com.pedropathing.geometry.Pose`).
- Hardware-specific classes live in `com.pedropathing.revhub.*` (dependency `com.pedropathing:revhub`), tuning in `com.pedropathing:tuning`.
- `Constants.create(HardwareMap)` builds `new Follower(localizer, drivetrain, foresight)`. Tuned values in `Constants` are `// TODO` placeholders (0 / FORWARD) — run AutoTune at http://192.168.43.1:10158 in order Mecanum → Pinpoint → Foresight → Tests and paste each tuner's output in. The robot will not follow paths until Foresight values are filled in.
- Docs: https://pedropathing.com

## FTC SDK 12.0 notes

- AprilTag clusters: `AprilTagDetection` may now be `AprilTagSingleDetection` or `AprilTagClusterDetection` — check with `instanceof` and cast (see README "Version 12.0").
- Requires Android Studio Narwhal 3 Feature Drop or later.

## Updating upstream

The `pedro-upstream` remote points at `Pedro-Pathing/Quickstart`. To pull SDK/Pedro updates mid-season:

```bash
git fetch pedro-upstream
git merge pedro-upstream/master
```
