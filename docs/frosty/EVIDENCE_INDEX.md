# Evidence index

Every claim a portfolio page or judge answer may make, linked to its evidence. **A claim not listed under
"allowed" must not be made.** Paths are relative to the repo root;
`F/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/frosty/`,
`T/` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/frosty/`.

## Allowed now (design and software claims, backed by code and tests)

| # | Claim | Code | Test / record |
|---|---|---|---|
| E1 | All control timing uses the hub's monotonic clock; the camera clock is only used to spot duplicates | `F/core/MonoClock`, `F/vision/VisionFrame` | `T/VisionTest.captureTimeSubtractsStalenessAndLatenciesOnce`, `sameCameraStampIsADuplicate` |
| E2 | Camera measurements are compared with odometry at the image's capture time | `F/core/PoseHistory`, `F/localization/LocalizationManager` | `T/LocalizationTest.delayedMeasurementIsComparedAtCaptureTimeNotNow` |
| E3 | A correction is never applied twice | `PoseHistory.shiftAll` | `T/LocalizationTest.correctionPropagatesOnceAndIsNotDoubleApplied` |
| E4 | Every rejected camera fix has exactly one logged reason | `F/localization/MeasurementGate` | `T/LocalizationTest.gate*` tests |
| E5 | Large errors need a deliberate, still-robot relocalization | `MeasurementGate`, `LocalizationManager` | `T/LocalizationTest.largeErrorNeedsRelocalizationNotRoutineUpdate`, `relocalizationRequiresStillnessThenAppliesFully` |
| E6 | Tags are used only while their HIVE is at rest | `F/localization/TagPoseSolver` | `T/LocalizationTest.solverRefusesMovingHiveUnmappedTagsAndNoTags` |
| E7 | No heading correction is applied (position only) | `TagPoseSolver`, `FrostyConfig.Loc.GAIN_HEADING=0` | `T/LocalizationTest.solverPositionIsCorrectNearHeadingSeamAndUsesOdometryHeading` |
| E8 | A missed detection is UNKNOWN, never a tip | `F/vision/HiveStateEstimator` | `T/ShootingTest.briefDropoutIsUnknownNotATip` |
| E9 | Feeding needs every readiness condition, held for a dwell, with hysteresis | `F/shooting/ShotReadiness` | `T/ShootingTest.reportsEveryInhibitAtOnce`, `permissionNeedsDwell`, `T/CoreTest.hysteresisDoesNotChatterAtThreshold` |
| E10 | Flywheel readiness uses measured encoder speed; an unmeasured target is never ready | `F/shooting/FlywheelMonitor` | `T/ShootingTest.unmeasuredReadySpeedIsNeverReady`, `readyBandHasHysteresis` |
| E11 | A tip during feeding closes the stopper in the same loop | `F/shooting/ShootingAssist` | `T/ShootingTest.tipDuringFeedClosesStopperSameLoopAndLogsCommittedBall` |
| E12 | Release or stick override returns control in the same loop | `ShootingAssist`, `FrostyAssistTeleOp.handOver` | `T/ShootingTest.releaseAndOverrideTakeEffectInTheSameLoop`, `T/Qual1mainControlsTest.assistHandOverMovesOnlyRotationStopperIntake` |
| E13 | The assist TeleOp drives exactly like the competition TeleOp | `F/opmodes/Qual1mainControls`, `F/hw/FrostyHardware` | `T/Qual1mainControlsTest.wheelPowersMatchQual1mainOverAGridOfInputs` |
| E14 | Ball positions account for ball height | `F/collection/BallProjector` | `T/CollectionTest.projectionAccountsForBallHeight` |
| E15 | Repeated frames never create duplicate tracks | `F/collection/BallTracker` | `T/CollectionTest.repeatedFrameDoesNotDuplicateOrInflate`, `twoBallsInOneFrameStayTwoTracks` |
| E16 | Small score changes do not switch targets | `F/collection/TargetSelector` | `T/CollectionTest.smallScoreChangesDoNotSwitchTarget` |
| E17 | Acquisition is claimed only from a debounced, held sensor reading; never without a sensor | `F/collection/AcquisitionConfirmer`, `CollectionController` | `T/CollectionTest.confirmationNeedsDebounceAndHold`, `ballThatBouncesOutIsRejected`, `unverifiedModeAttemptsButNeverClaimsAcquisition` |
| E18 | Collection stops on cancel, time budget and stale pose, and replans after big corrections | `CollectionController` | `T/CollectionTest.cancelBudgetAndStalePoseStopTheRobot`, `largeCorrectionForcesReplan` |
| E19 | Only one component commands each actuator | `F/core/ActuatorArbiter`, `FrostyHardware.allowed` | `T/CoreTest.onlyOneOwnerPerActuator`, `claimAllIsAllOrNothing` |
| E20 | Camera pipeline switches cannot feed stale or wrong-pipeline frames to either consumer | `F/vision/PipelineScheduler` | `T/VisionTest.framesAroundASwitchAreRejectedWithReasons` |
| E21 | Logging never blocks the robot loop | `F/log/EventLog`, `JsonlFileSink` | `T/EventLogTest.neverBlocksAndReportsDrops` |
| E22 | Uncalibrated features stay off and say why | `F/FrostyFactory`, `FrostyConfig` | `T/FactoryTest.everyFeatureIsBlockedTodayWithReasons` |
| E23 | State diagrams match the code | `tools/frosty/state_diagrams.py` → `docs/frosty/diagrams/*.mmd` | `tools/frosty/test_tools.py.test_state_diagrams_cover_every_state` |
| E24 | Same recorded fixes can be replayed through different estimators | `F/localization/LocalizationReplay`, `T/ReplayCli` | `T/LocalizationTest.replayOfLogOnlyRunAppliesCorrectionsAndIsLabelled` |

All of the above were verified on 2026-11-28 by `./gradlew :TeamCode:testDebugUnitTest` (130 run, 0 failed,
1 skipped) on **synthetic inputs**. They show the logic does what it says. They do **not** show anything about
Frosty's real performance.

## Not allowed until measured (no evidence exists yet)

| Claim | Evidence required |
|---|---|
| "The assist improves scoring / is faster / prevents wasted shots" | `sheets/p1_trials.csv` with agreed trial counts, baseline and assisted, from ROBOT logs |
| "It detects HIVE tips reliably" | Vision Capture logs plus operator marks; false-tip and missed-tip counts |
| "Adaptive collection collects more / faster" | `sheets/p2_trials.csv` incl. held-out layouts; observer-confirmed pickups |
| "Ball positions are accurate to X in" | Projection check against tape-measured positions |
| "Localization error is reduced to X in" | `sheets/p3_reference_poses.csv`, odometry vs corrected, same trials or replay |
| Any screenshot, plot or image of robot behaviour | Must come from a ROBOT log or a real camera snapshot. Never from SYNTHETIC fixtures. |
| Any statement about who wrote what | The team's own record. Code was generated with AI assistance (see portfolio drafts). |
