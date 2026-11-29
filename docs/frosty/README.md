# Frosty control projects (Team 12096 Absolute Zero, BIOBUZZ 2026-27)

Three connected control features for Frosty, built into the team's existing robot code:

| # | Feature | Short description |
|---|---|---|
| 1 | HIVE-aware shooting assist | Driver holds LT; the robot turns onto the target and feeds only when the target is fresh, the HIVE is at rest, aim is inside tolerance and the **measured** flywheel speed is ready. A HIVE tip pauses feeding. |
| 2 | Adaptive collection | Detects POLLEN, keeps tracks, chooses a target with an explainable cost, drives with Pedro, approaches with vision, verifies acquisition with a sensor (Frosty has none yet), retries or abandons. |
| 3 | Confidence-aware localization | Compares camera position fixes with odometry **at capture time**, accepts or rejects each one with a single logged reason, and applies a fixed-gain correction everyone uses. |

Everything is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/frosty/`. See
[IMPLEMENTATION_MAP.md](IMPLEMENTATION_MAP.md) for the file-by-file map.

## Status (2026-11-28). Read this before claiming anything.

These columns are kept separate on purpose. A passing unit test is **not** a robot result.

| Feature | Implemented in code | Build verified | Simulation / replay verified | Physically tested on Frosty | Ready for competition |
|---|---|---|---|---|---|
| Shared core (clock, frames, pose history, log, ownership, config) | Yes | Yes | Unit tests on synthetic data | NOT TESTED | No |
| P1 shooting assist state machine + readiness | Yes | Yes | Unit tests on synthetic data | NOT TESTED | **No — blocked** |
| P1 HIVE-state observation | Yes (built on an unvalidated hypothesis) | Yes | Unit tests on synthetic data | NOT TESTED — **no camera on Frosty** | **No — blocked** |
| P1 flywheel readiness + launch dip | Yes | Yes | Unit tests on synthetic data | NOT TESTED (READY_SPEED not measured) | **No — blocked** |
| P2 projection, tracking, selection, recovery | Yes | Yes | Unit tests on synthetic data | NOT TESTED — no camera, Pedro gains not in repo | **No — blocked** |
| P2 confirmed acquisition | Yes (logic) | Yes | Unit tests with a fake sensor | NOT POSSIBLE — **no intake sensor on Frosty** | **No — hardware missing** |
| P3 gate + corrector + replay | Yes | Yes | Unit tests + replay of a synthetic log | NOT TESTED — no camera, tag map unmeasured | **No — blocked** |
| Assist TeleOp with all features OFF | Yes | Yes | Controls proven equal to qual1main by unit test | NOT TESTED | No (drive it in practice first) |
| Rename "Diddy TeleOp" to "qual1main TeleOp" | Yes | Yes | n/a | NOT TESTED | Check the Driver Station list once |

Every physical result in every document is **NOT YET MEASURED**. Nothing here has run on Frosty.

## Return to the original controls

Nothing about the competition TeleOp's behaviour changed. Its Driver Station name is now
**"qual1main TeleOp"** (it was "Diddy TeleOp"). Select it to drive exactly as before. The new OpModes are
separate entries in the "Frosty" and "Frosty Diagnostics" groups.

## Build, test, deploy (reproducible)

```bash
export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
export ANDROID_HOME=~/Library/Android/sdk
```

```bash
./gradlew assembleDebug
```

```bash
./gradlew :TeamCode:testDebugUnitTest
```

```bash
python3 -m unittest discover -s tools/frosty -p 'test_*.py'
```

```bash
./deploy.sh
```

Results recorded on 2026-11-28 are in [AUDIT.md](AUDIT.md).

## Logs

Every frosty OpMode writes `/sdcard/FIRST/frosty_logs/<OpMode>_<runId>.jsonl` on the Control Hub (schema:
[LOG_SCHEMA.md](LOG_SCHEMA.md)). Pull them into the repo and keep the originals unchanged:

```bash
adb pull /sdcard/FIRST/frosty_logs logs/raw/
```

```bash
python3 tools/frosty/analyze.py logs/raw/ --p1-sheet docs/frosty/sheets/p1_trials.csv --p2-sheet docs/frosty/sheets/p2_trials.csv --p3-refs docs/frosty/sheets/p3_reference_poses.csv
```

`logs/raw/` holds original robot logs and is committed. Never edit those files. `logs/synthetic/` is for
generated fixtures only. `tools/frosty/out/` is generated output and is gitignored.

## Documents

* [CALIBRATION_CHECKLIST.md](CALIBRATION_CHECKLIST.md): hardware and calibration steps, in order
* [FRAMES.md](FRAMES.md): coordinate frames, units, headings and timestamps
* [PROJECT1.md](PROJECT1.md), [PROJECT2.md](PROJECT2.md), [PROJECT3.md](PROJECT3.md): design, limits and the physical test procedure for each project
* [sheets/](sheets/): blank results sheets
* [PORTFOLIO_P1.md](PORTFOLIO_P1.md), [PORTFOLIO_P2.md](PORTFOLIO_P2.md), [PORTFOLIO_P3.md](PORTFOLIO_P3.md): one-page portfolio drafts
* [SYSTEM_DIAGRAM.md](SYSTEM_DIAGRAM.md), [EVIDENCE_INDEX.md](EVIDENCE_INDEX.md), [AUDIT.md](AUDIT.md)
* [UNRESOLVED.md](UNRESOLVED.md): blockers and open issues
* [CHANGELOG.md](CHANGELOG.md)
* [EXPLAIN_BACK.md](EXPLAIN_BACK.md): questions students answer in their own words before judging
