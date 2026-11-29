# Project 1: HIVE-aware shooting assist

## What it does

While the driver holds **LT** in *Frosty Assist TeleOp*, the assist owns **rotation, the stopper and the
intake**. The driver keeps forward/strafe, and the flywheel keeps running at 0.56 power exactly as in qual1main.
It turns the robot onto our alliance's HIVE CELL. It feeds (stopper open + intake) **only** when every one of
these has held for the dwell time (`ShotReadiness`):

| Condition | Measured from |
|---|---|
| assist still requested | LT held / auto action active |
| fresh, unambiguous target observation | Limelight tag frame ≤ `Vision.MAX_FRAME_AGE` old |
| HIVE state READY | `HiveStateEstimator` |
| aim inside tolerance (enter 1.5°, leave above 2.5°) | tx at capture, minus rotation since capture (odometry) |
| flywheel speed inside its ready band | **encoder velocity** (`FlywheelMonitor`), with hysteresis |
| feeder ready | stopper not still travelling back |

Releasing LT, or moving the right stick past 0.25, hands control back **in the same loop**.

State machine (generated from the code: [diagrams/shooting_assist.mmd](diagrams/shooting_assist.mmd)):

```mermaid
stateDiagram-v2
    [*] --> MANUAL
    MANUAL --> ACQUIRE : requested
    ACQUIRE --> ALIGN : target acquired
    ACQUIRE --> FAULT : no target within acquire timeout
    ALIGN --> READY : all conditions met
    ALIGN --> FAULT : not ready within align timeout
    READY --> FEED : stable for dwell
    READY --> ALIGN : lost
    FEED --> RECOVER : readiness lost during feed
    FEED --> READY : feed window complete (bounded)
    RECOVER --> READY : readiness restored
    RECOVER --> FAULT : not recovered within timeout
    ACQUIRE --> MANUAL : released / override / cancel
    ALIGN --> MANUAL : released / override / cancel
    READY --> MANUAL : released / override / cancel
    FEED --> MANUAL : released / override / cancel
    RECOVER --> MANUAL : released / override / cancel
    FAULT --> MANUAL : released
```

## Frosty's feeder, and what happens mid-feed

Frosty has no separate feeder. Balls wait against the **stopper servo** while the intake pushes; opening the
stopper lets them into the flywheel. The stopper can close at any moment, but a ball already past it **will be
launched**, because nothing can pull it back. So if readiness is lost during FEED (a tip, target loss,
misalignment, flywheel drop), the assist closes the stopper and stops the intake feed in that same loop. If the
stopper had been open longer than its travel time, it logs `committed_launch_possible: true`. Nothing else is
attempted.

## What is and is not confirmed

* A **feed command** is only a command.
* A **flywheel dip** (`launch_detected`) is physical evidence that something passed through the flywheel.
* Whether a ball **scored** is recorded by a human observer on the results sheet. The software never claims a score.

## How READY / MOVING / UNKNOWN / LOST are decided (and where it is ambiguous)

Evidence comes from consecutive *new* frames (duplicate camera results are ignored):

1. **Which tag cluster is visible.** Tags 30–45 sit on the CELL bottoms facing down (manual 9.9).
   **Hypothesis:** only the up-facing CELL's cluster is visible from below, so a change of visible cluster means a tip. This is unvalidated; see the feasibility capture below.
2. **Vertical angle (ty) of the cluster.** On a flat floor the robot's own motion changes ty slowly. A jump above `Hive.TY_JUMP`, or a rate above `Hive.MOTION_RATE`, counts as motion. While the robot turns faster than `Hive.ROBOT_TURN_LIMIT`, this test is not trusted and the state is UNKNOWN.
3. **Time since the last detection.** Above `UNKNOWN_AFTER` → UNKNOWN. **A missed detection is never treated as a tip.** Above `LOST_AFTER` → LOST.

READY requires `STABLE_FRAMES` consistent frames **and** `STABLE_TIME`. MOVING holds for `MOVING_HOLD` after the
last motion evidence. "Confidence" means only *consistent frame count and duration*; there is no probability.

Ambiguous cases, stated honestly:
* A tip that happens entirely while the camera is occluded is noticed only when the cluster reappears changed.
* A HIVE that is bumped but does not tip may briefly read MOVING. That is a safe failure: feeding pauses.
* If both clusters are visible at once, the state is UNKNOWN and there is no valid target.
* Aim is at the cluster centre plus a calibrated offset. Whether that is the best aim point must be shown by trials.

## Feasibility capture (do this first, before any threshold tuning)

Imagery is missing (no camera on Frosty), so HIVE-state detection is **unvalidated**.
1. Mount the Limelight in its final position. Run **Frosty Vision Capture**, tags pipeline.
2. From every shooting position you plan to use, record 30 s at rest. Press A for snapshots.
3. Have a teammate tip the HIVE by launching balls into it (only as the rules allow, on a practice field). Press X at each tip and Y when it is at rest again. Repeat ≥10 tips per side.
4. Occlude the camera with a hand for ~0.5 s, five times, pressing B at the start and end.
5. Download the snapshots from the Limelight web UI and keep them with the log in `logs/raw/`. Annotate tag IDs, the cluster centre and the state, and keep accepted and rejected examples. Use real images only.
6. Decide: is the visible-cluster change reliable? Is ty motion visible? If not, the HIVE-state feature stays off, and that is a valid result to report.

## Physical test procedure

**Pilot first:** about 5 trials per mode to fix the procedure. Pilot trials are recorded but not used in the comparison. Then agree on the main trial count **before** collecting comparison data (suggest ≥20 per mode per distance).

* **Baseline:** qual1main TeleOp. The driver aims by eye and shoots with B, using the same distances, pieces (POLLEN), battery range and driver.
* **Assisted:** Frosty Assist TeleOp, holding LT.
* **Distances:** at least two marked spots, measured with a tape and recorded.
* **Scenarios:** target acquisition from 20° off; repeated launches; HIVE tips; brief occlusion; complete target loss; driver cancellation (release, and stick override).
* **Record per trial** (on `sheets/p1_trials.csv`): launched (dip seen and/or observer), scored (observer's criterion: the ball comes to rest in the CELL or causes a tip), tip during trial, tip→ready time, false tip, wrong feed permission (the stopper opened while a condition was actually false), unneeded inhibit (blocked while everything was actually fine), failures and recovery.
* **Include every valid trial.** Write each exclusion and its reason on the sheet (for example "ball jammed in intake before launch").

## What would justify keeping it

Decide this before testing. Suggested: keep the assist only if, at the same distances and conditions,
scored/attempt is **not lower** than the baseline, there are **zero** wrong feed permissions during observed tips,
and the median tip→ready time is shorter than the driver's re-aim time. Otherwise leave it off and report what
was learned.

## Results

| Measure | Baseline | Assisted |
|---|---|---|
| Scored / attempts | NOT YET MEASURED | NOT YET MEASURED |
| Wrong feed permissions | NOT YET MEASURED | NOT YET MEASURED |
| False tip detections | n/a | NOT YET MEASURED |
| Median tip→ready (s) | NOT YET MEASURED | NOT YET MEASURED |

Shooting on the move is **not implemented**. It needs calibrated stationary assistance first, and its own evidence.
