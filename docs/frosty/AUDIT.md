# Combined system audit (2026-11-28)

Scope: the whole `frosty` package plus its integration with the existing robot code. Method:
1. My own checks while building.
2. An independent read-only code review (a separate reviewer agent given the code and the audit questions, not my conclusions).
3. Fixes for every confirmed finding, each committed separately.
4. A full rebuild and every test re-run.

## Software checks: exactly what ran

| Check | Command | Result |
|---|---|---|
| Debug APK build | `./gradlew assembleDebug` | **PASS** (exit 0) |
| All JUnit tests (team's existing + frosty) | `./gradlew :TeamCode:testDebugUnitTest` | **PASS**: 130 run, 0 failed, 1 skipped (`ReplayCli`, which runs only when given a real log) |
| Frosty JUnit tests | same | 97 of the 130 |
| Analysis-tool tests | `python3 -m unittest discover -s tools/frosty -p 'test_*.py'` | **PASS**: 5 run |
| No wall-clock time or sleeps in control code | `grep -rnE 'currentTimeMillis\|Thread.sleep\|ElapsedTime' frosty/` | only in comments explaining why they are not used |
| State diagrams match code | `python3 tools/frosty/state_diagrams.py` | regenerated and committed |
| Pre-existing failures before any change | `assembleDebug` + unit tests on the original repo | none (33 tests passed) |

Every test uses **synthetic** inputs. None of this is evidence of robot behaviour.

## Audit questions

| Question | Finding |
|---|---|
| **Coordinate consistency** | One field frame (Pedro, inches, radians CCW+) for every consumer. Robot frame +x forward, +y left. Bearing = −tx. Reviewer confirmed the aim, projection, solver and mecanum signs. The drive mixing equals qual1main over an input grid (test). |
| **Timestamps** | `System.nanoTime` only. Camera latency is subtracted once, in `VisionFrame`. The camera stamp is used for dedupe only. The SDK's `getControlHubTimeStampNanos` is wall-clock based (checked in bytecode) and is not used. |
| **Pipeline scheduling** | One owner. Each switch bumps a generation. Frames from the wrong pipeline, captured before the switch, or inside the settle time are rejected with a reason. **Fixed:** a refused switch is now re-sent; repeated results are reported once as "duplicate"; Vision Capture no longer feeds ball frames to the HIVE estimators. Production OpModes use one fixed pipeline each. |
| **Actuator ownership** | `ActuatorArbiter` plus checks in `FrostyHardware`, with denials logged. The driver/assist hand-over is in one function (tested). `stopAll()` in every `finally` block. **Fixed:** FAULT used to keep ownership until LT was released; it now returns control immediately. |
| **Loop performance** | Logging is on a background thread with a bounded queue that never blocks. Telemetry is 10 Hz in the TeleOp. Remaining minor costs (not fixed): a few small objects and two `String.format` calls per loop in the HIVE estimators; telemetry not throttled in the diagnostic and auto OpModes (the SDK transmits at most every 250 ms by default). **Measure `loop_stats` on the robot.** |
| **Cancellation and bounds** | Assist: release or override in the same loop, acquire/align/recover timeouts, bounded feed windows. Collection: cancel, time budget, path timeout. **Fixed:** FINAL now has a timeout and stops if the footprint leaves the corridor. |
| **Stale data and missing sensors** | Missing camera → "no camera" blockers. Missing sensor → UNVERIFIED mode. Missing history → measurement rejected. **Fixed:** a frozen pose while driving now counts as stale (`PoseWatchdog`); the TeleOp keeps driving if the Pinpoint fails. |
| **Localization ↔ collection** | Corrections are announced to the collection controller. **Fixed:** ball tracks now shift with each correction (they used to stay in the old frame), and a pending replan flag can no longer fire after leaving APPROACH/FINAL. |
| **Localization ↔ shooting** | Aim uses the rotation since capture from the same history. *Latent, not fixed:* after a heading correction, one loop would compare a pre-correction heading with a shifted history. This cannot happen today because the heading gain is 0 and the solver is position-only. Revisit if heading correction is ever enabled. |
| **Blockers really block** | **Fixed:** the blocker lists now include every param each feature consumes (geometry, latency, settle, weights, HIVE thresholds for correction). The baseline also needs a measured route and a verified corridor. Every `Features.*` flag is false. |

## Review findings and what was done

| Severity | Finding | Done |
|---|---|---|
| HIGH | FAULT kept assist ownership | Fixed, `4c5db42` |
| HIGH | Incomplete blocker lists; baseline gated only on Pedro | Fixed, `47d872f` |
| MEDIUM | Duplicate frames re-solved/re-logged every loop | Fixed, `e1bf5b2` |
| MEDIUM | TeleOp depended on the Pinpoint | Fixed, `63ad5c4` |
| MEDIUM | Tracks not shifted by corrections; stale replan flag | Fixed, `a756b1e` |
| MEDIUM | Pose freshness only checked NaN | Fixed, `a756b1e` |
| MEDIUM | FINAL unbounded / ignored the corridor | Fixed, `a756b1e` |
| MEDIUM | Failed pipeline switch never retried; capture fed ball frames to HIVE | Fixed, `e1bf5b2` |
| MEDIUM | Per-loop allocations / unthrottled diagnostic telemetry | Not fixed (minor); measure on robot |
| note | Flywheel power 0.56 is duplicated in `FrostyConfig` and `qual1main.java` | Not fixed: `qual1main.java` is left untouched on purpose. Change both together. |

## Physical behaviours that remain UNTESTED (all of them)

* The assist TeleOp driving with features off (expected identical to qual1main, proven only by the arithmetic test).
* The "qual1main TeleOp" name in the Driver Station list.
* Loop time on the Control Hub with logging on.
* Log files actually being written to `/sdcard/FIRST/frosty_logs`, and pulled with adb.
* Flywheel ready speed, launch dip size, stopper travel time.
* HIVE-state observation, aim, feed gating, tip recovery (needs a camera).
* Ball projection, tracking, selection, Pedro paths, final approach, corridor limits (needs a camera and Pedro values).
* Acquisition confirmation (needs a sensor).
* Tag field map, the Limelight axis convention, the correction gain, error against reference poses (needs a camera and measurements).
* Pinpoint `setPose` writes during motion.
