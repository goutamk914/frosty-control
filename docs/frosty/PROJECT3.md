# Project 3: confidence-aware camera/odometry correction

## Discovery findings

* **Odometry** comes from the goBILDA Pinpoint through Pedro's `PinpointLocalizer`. In the repo, the Pinpoint pod offsets are 0 and the Pedro gains are all 0; the team says AutoTune was run, but the values are not in the repo.
* **Pose writes reach the Pinpoint itself.** `PinpointLocalizer.setPose` calls `GoBildaPinpointDriver.setPosition` (checked in the 3.0.1 bytecode). Writing a corrected pose therefore changes the Pinpoint's internal position estimate. It does not reset the encoders. This is required so that Pedro's path following uses the corrected pose. Writes are rate-limited (`Loc.MIN_INTERVAL`) because each one is an I2C transaction.
* **How the pose reaches every consumer.** It goes through one pose: TeleOp uses the standalone localizer and autos use the follower. Shooting aim, ball placement and Pedro all read it. Corrections are announced to listeners (collection replans).
* **There are no fixed field references.** BIOBUZZ's only AprilTags are on the HIVE CELLS, which tip. Tags are used only while that HIVE is READY, with a tag pose measured for that rest state (`TagFieldMap`). That map is **empty** (unmeasured), so no measurement can be produced: a **blocker**. We do not fabricate a field map.
* **Observability: position only.** The camera's reported rotation is not used. Limelight's documented target-space axes (+X right, +Y down, +Z out) are left-handed, so its rotation cannot be trusted until checked on the real camera. Heading comes from odometry at capture time, `headingObservable=false`, and the heading gain is 0. **No heading correction is applied.**

## Estimator (deliberately simple)

For an accepted measurement, compare it with odometry **at the capture time** (`PoseHistory`), then move the
**current** pose by `GAIN_XY × (measured − predicted)`. This is a fixed-gain (complementary) correction. There is
no Kalman filter, because we have no measured noise model to justify covariances, so none are invented. The gain
is chosen by **replaying real logs** against reference poses. After a correction the history is shifted, so a
delayed, older frame is not applied twice.

## Acceptance gate (`MeasurementGate`): first failing check is the logged reason

`MALFORMED → DUPLICATE → FROM_FUTURE / STALE → NO_HISTORY → OUT_OF_FIELD → TOO_FEW_TAGS → TOO_FAR →
TAG_DISAGREEMENT (per-tag spread) → BAD_HEIGHT (solved origin not on the floor) → ROBOT_MOVING / ROBOT_TURNING
→ INNOVATION_TOO_LARGE / HEADING_INNOVATION_TOO_LARGE → RATE_LIMITED → ACCEPTED`

**Large errors are not silently rejected or applied.** Routine updates reject disagreements above
`MAX_INNOVATION`. A deliberate **relocalization** is different: the driver presses Y, the robot must then be
still for `RELOC_STILL`, and the update accepts up to `RELOC_MAX` and applies it fully (position only).

## Modes (Frosty Localization Diagnostic, chosen in INIT)

* **ODOMETRY_ONLY:** measurements are logged but not evaluated.
* **LOG_ONLY:** measurements are evaluated and logged with the correction they *would* apply.
* **CORRECT:** corrections are applied. It is automatically downgraded to LOG_ONLY while blockers exist.
* **Replay:** offline, on the same robot code:

```bash
FROSTY_REPLAY_IN=logs/raw/<run>.jsonl FROSTY_REPLAY_MODE=CORRECT FROSTY_REPLAY_GAIN_XY=0.3 ./gradlew --no-daemon :TeamCode:testDebugUnitTest --tests '*ReplayCli*'
```

Replay output run ids start with `REPLAY-of-` and are never mixed with robot results.

## Tag field map: how to measure it (needed before any correction)

For each HIVE and each rest state (audience CELL up / far CELL up):
1. With the HIVE at rest, measure each tag-cluster centre in field inches from two field walls, and its height above the tiles.
2. Measure the tilt of the CELL bottom (inclinometer app) and the cluster's orientation.
3. Record the method, the people involved and the date. Enter the values in a `TagFieldMap.builder("source")` and commit them. Never estimate the values from the manual drawing alone.

## Physical validation procedure

Ground truth is a **tape-measured reference pose** (mark 6 spots on the tiles, each with x, y and heading,
measured from the walls). The fused estimate is never used as its own truth.

1. **Stationary.** Place the robot on each reference spot (A = mark in the diagnostic) and record truth vs estimate on `sheets/p3_reference_poses.csv`.
2. **Drive and return.** Drive a 2-minute loop and return to a reference spot. Repeat 5×.
3. **Turning.** Spin 5 times in place on a reference spot.
4. **Occlusion.** Cover the camera for 3 s mid-drive.
5. **Moving observations.** Record while driving slowly past the HIVE.

Run each in LOG_ONLY so the raw odometry is preserved. Then replay the same logs as ODOMETRY_ONLY and as CORRECT
across a range of gains. **Report position and heading errors separately.** Estimator error (pose vs truth) is not
the same as path-following error (where the robot actually stopped vs where it was told to go). Report rejected
observations, useful fixes that were wrongly rejected (from the replay plots), and any pose jumps and their
downstream effects.

## Results

| Estimator | Trials | Median position error | Worst position error | Median heading error | Worst heading |
|---|---|---|---|---|---|
| Odometry only | NOT YET MEASURED | | | | |
| Corrected (replay) | NOT YET MEASURED | | | | |
