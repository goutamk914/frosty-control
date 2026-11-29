# Hardware and calibration checklist (do these in order)

Each value lives in `frosty/core/FrostyConfig.java` as a `Param`. After you measure one, replace
`Param.provisional(...)` with `Param.measured(name, value, unit, "who, date, OpMode + log file", meaning)`.
Never mark a value MEASURED unless you measured it on Frosty. Bump `CONFIG_VERSION`.

Legend: ☐ not done · HW = hardware needed

## 0. Hardware (blockers today)

| ☐ | Item | Why | Status 2026-11-28 |
|---|---|---|---|
| ☐ | **Mount a Limelight 3A** where it can see both the HIVE CELL bottoms (tilted up) and balls on the floor. Configure it as `limelight`. | All vision for P1/P2/P3 | **MISSING (HW)** |
| ☐ | **Intake/transfer ball sensor** (for example a REV 2m ToF), placed where a ball sits only after it is truly held. | P2 confirmed acquisition | **MISSING (HW)** |
| ☐ | Paste the team's Pedro AutoTune values into `pedro/Constants.java`, then set `Features.PEDRO_CONSTANTS_FILLED = true` | Any Pedro path, and correct Pinpoint pod offsets | Values not in repo |
| ☐ | Confirm Pinpoint pod type, offsets and directions (Pinpoint tuner) | Odometry accuracy | Offsets are 0 in repo |
| ☐ | Confirm the flywheel motor model and gearing (ticks/rev, ratio) | RPM conversion in docs | Assumed 28 t/rev, 1:1 |
| ☐ | Measure Frosty's footprint and the intake mouth position | Corridor and approach geometry | Placeholders |

## 1. Driver-station sanity

1. ☐ Run **qual1main TeleOp**. It must drive exactly as before; only the name changed.
2. ☐ Run **Frosty Assist TeleOp RED/BLUE** with every feature off. It must drive identically. The Assist line should read "OFF: …".
3. ☐ Pull the log with `adb pull` and run `analyze.py`. Check that `loop_stats` average and max are close to qual1main's loop time.

## 2. Flywheel (Project 1). OpMode: **Frosty Flywheel Calibration**

1. ☐ Charged battery. Record the voltage on the sheet.
2. ☐ A = on, wait for the "Steady window" line. Record the mean, min and max at power 0.56. Repeat 3×, and at a lower battery voltage.
3. ☐ Set `Flywheel.READY_SPEED` to a value the flywheel reliably holds, and `TOL_BELOW`/`TOL_ABOVE` from the spread you saw.
4. ☐ Shoot 10 balls (RB intake, hold B). Mark X/Y for scored/missed. From the log, measure the size of the speed dip per ball. Set `LAUNCH_DIP` comfortably below the smallest real dip and above the noise.
5. ☐ Film the stopper with a phone's slow-motion mode to measure HOLD→FIRE travel. Set `Feed.SERVO_TRAVEL`.

## 3. Camera (all projects). OpMode: **Frosty Vision Capture**

1. ☐ Measure the lens position from the robot's rotation center (forward, left, height) and its yaw/pitch. Set `Camera.*`.
2. ☐ Transport latency: point the camera at a blinking LED driven by the hub, or compare the frame-arrival period. Record the method. Set `Camera.TRANSPORT_LATENCY` (otherwise leave 0 and say so).
3. ☐ Tag-convention check (P3): place the camera 30 in in front of a printed 36h11 tag. Move it 10 in right, then 10 in up, then 10 in back, and record how `lensPosInTag` x/y/z change. Fix `LimelightSource.lensPosInTag` if needed, then set `Loc.TAG_CONVENTION_VERIFIED = true`.
4. ☐ HIVE feasibility (P1): see [PROJECT1.md](PROJECT1.md) "Feasibility capture". Decide whether the visible-cluster hypothesis holds.
5. ☐ Ball pipeline: train/check the detector on POLLEN, confirm the class names, and update `Collect.radiusFor`.

## 4. HIVE state thresholds (P1)

☐ From the capture logs plus operator marks (X = tipped, Y = at rest), set `Hive.*` so that every real tip reads MOVING within the hold time and no at-rest period reads MOVING. Record false tips. Set `Aim.TX_OFFSET` = the tx reading when Frosty is truly aimed at the CELL center. After that, set `Features.HIVE_VISION = true`.

## 5. Aim controller (P1)

☐ With the assist engaged on a valid target, tune `Aim.KP/KS/MAX_TURN` for no overshoot. Set `ENTER_TOL`/`EXIT_TOL` from where launches actually score at each distance on the sheet.

## 6. Localization (P3). OpMode: **Frosty Localization Diagnostic**

☐ Measure the tag field map for each HIVE rest state (see [PROJECT3.md](PROJECT3.md)). ☐ Run LOG_ONLY sessions. ☐ Replay them with a range of `GAIN_XY` values (ReplayCli) and choose the gain against reference poses. ☐ Set the gate thresholds from the distributions of accepted and rejected fixes.

## 7. Collection (P2). OpMode: **Frosty Adaptive Collection** (TRACK_ONLY first)

☐ Projection check against tape-measured ball positions. ☐ Set the track gate/confirm/expiry from recordings. ☐ Measure the corridor on the field and set `Collect.CORRIDOR_*` (and VERIFIED). ☐ Install and calibrate the intake sensor: `ACQ_THRESHOLD`, `ACQ_DEBOUNCE`, `ACQ_HOLD`.

## 8. Enabling a feature

Set its `Features.*` flag to true only after its checklist section is done **and** its physical test procedure has been run. The OpMode init screen must then show no blockers.
