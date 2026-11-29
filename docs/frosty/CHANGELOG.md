# Change log

## 2026-11-28: frosty-control 0.1.0 (offline work; nothing tested on the robot)

* **New repo.** Copied from `az-biobuzz-pp-quickstart` @ `ddc455c` (FTC SDK 12.0.0, Pedro 3.0.1, Panels 1.0.13), unmodified.
* **Shared core.** Monotonic clock, frames/angles, capture-time pose history, dwell/hysteresis, single actuator owner, `Param`/`FrostyConfig` (status per value, features default OFF), non-blocking JSONL event log.
* **Vision layer.** Timestamped frames (capture = read − staleness − camera latencies − transport). The SDK's `getControlHubTimeStampNanos` is wall-clock based and is not used. Single-owner pipeline scheduler; BIOBUZZ tag layout.
* **P3.** Tag map per HIVE rest state (empty), position-only solver, ordered acceptance gate, fixed-gain corrector with history shift, relocalization path, replay tool.
* **P1.** HIVE-state estimator, flywheel monitor (measured speed, launch dip), readiness rule, assist state machine, assist TeleOp.
* **P2.** Ball projection with ball height, tracker, corridor geometry, cost-based selector, sensor confirmer, recovery state machine, adaptive auto and fixed-route baseline.
* **Diagnostics.** Flywheel calibration, localization diagnostic, vision capture.
* **Tools.** `analyze.py`, `state_diagrams.py`, synthetic fixture, tool tests.
* **Rename.** Every "diddy" became "qual1main". The competition TeleOp is now listed as **"qual1main TeleOp"** on the Driver Station; its behaviour is unchanged.
* **Fixes from the independent code review** (see AUDIT.md):
  * FAULT now hands control back to the driver.
  * Blocker lists are complete.
  * Camera results are deduped at the source, and refused pipeline switches are retried.
  * The TeleOp survives a missing or failed Pinpoint.
  * Ball tracks follow corrections.
  * A frozen pose stops motion.
  * FINAL is bounded and stays in the corridor.
* **Fixes made during development.**
  * Tracker could merge two balls detected in one frame.
  * A ball bouncing out during COLLECT was ignored until the window ended.
  * Relocalize stillness check.
  * Replaced an unverified 3D tag rotation with a position-only solve.
