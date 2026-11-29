# Unresolved issues and blockers (2026-11-28)

## Hardware blockers

| # | Blocker | Blocks | Next step |
|---|---|---|---|
| H1 | **No Limelight on Frosty** | All of P1 vision, all of P3, all of P2 perception | Mount it, then run Vision Capture |
| H2 | **No intake/transfer ball sensor** | P2 confirmed acquisition (UNVERIFIED mode only) | Choose a sensor and a location where only a truly held ball triggers it |
| H3 | **Pedro AutoTune values not in `pedro/Constants.java`** (all 0; Pinpoint pod offsets 0) | Every Pedro path (P2 RUN, baseline); odometry accuracy | Paste the team's values in, then set `PEDRO_CONSTANTS_FILLED=true` |

## Calibration blockers

Every `Param.provisional` in `FrostyConfig` (see the "blocker" records in any log, or `FrostyFactory`). The
important ones:
* `Flywheel.READY_SPEED` (NaN, so the flywheel is never "ready")
* camera mount and transport latency
* HIVE thresholds and `Aim.TX_OFFSET`
* the tag field map per HIVE rest state (empty)
* `TAG_CONVENTION_VERIFIED`
* the collection corridor
* the detector class names.

## Unvalidated assumptions

1. **HIVE visibility.** Only the up-facing CELL's tag cluster is visible from the robot, so a change of visible cluster means a tip.
2. **Limelight axes.** The target-space axis signs used in `LimelightSource.lensPosInTag`.
3. **Field frame.** The field corner and axes in `FieldPositions` match the BIOBUZZ field drawing, and the field is mirrored at x = 72.
4. **Flywheel encoder units.** 28 ticks/rev at 1:1 (only affects the RPM shown on telemetry and in docs).
5. **HIVE keep-out.** The HIVE frame keep-out circle (orientation of the frame not taken from the manual text).

## Open software items

* Shooting on the move: deliberately not implemented.
* An autonomous shooting action that reuses `ShootingAssist` (source "auto") is not wired into an auto yet. The state machine supports it (requested = action active, bounded by its timeouts).
* Robot-set code (`singleshooter/` etc.) does not use the frosty package.
* The rules were read from the HTML manual (believed TU11). The Team Update PDF was saved but not parsed. Re-check G407/G408/G417/AUTO rules against the latest TU.
* The 2026-27 Control Award criteria were read from manual 6.3.7 (Table 6-8); re-check against the current judging guide.

## Code review findings

See [AUDIT.md](AUDIT.md).
