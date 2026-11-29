# Project 2: adaptive collection with confirmed acquisition

## Hardware reality (2026-11-28)

* **No camera** on Frosty, so there are no detections.
* **No intake/transfer sensor**, so acquisition **cannot be confirmed**. The controller therefore runs in an explicitly labelled **UNVERIFIED** mode. Attempts are logged as `NOT_VERIFIED`, and pickups are never counted. Reaching the ball, the ball disappearing from view, or running the intake for a time are **not** treated as acquisition.
* **Pedro gains are not in the repo**, so nothing that follows a Pedro path will move (`PEDRO_CONSTANTS_FILLED=false`).

## Pieces we can collect

Frosty's intake takes balls. Per the manual (9.8): POLLEN ≈ 2.8 in (yellow); NECTAR ≈ 3.6 in (red/blue).
G408 forbids controlling the **opponent's** NECTAR, and the detector's class names are not known yet, so
**only POLLEN is tracked by default** (`Collect.radiusFor`). G407 caps control at 4 elements.

## What Pedro does vs what we do

| Pedro (library) | Ours |
|---|---|
| Follows a straight path we give it (`Paths.line(a,b).linear(a,b)`), runs manual drive, stops | Detection → field position (with ball height and capture-time pose), persistent tracks, target choice and hysteresis, corridor check, approach pose for the intake, vision-guided final approach, acquisition check, retry/abandon, time budget, cancellation, replan after corrections |

Only one drivetrain command path is active per loop: `follow` during APPROACH, `manual`/`stop` otherwise.
Pedro's `manual()` and `stop()` clear the path state (checked in the 3.0.1 bytecode).

## Perception

* **Projection** (`BallProjector`). The ray through (tx, ty) is rotated by the measured camera pitch and yaw, then intersected with the plane at **ball-centre height** (one radius up). Rays shallower than `MIN_DEPRESSION` and ranges beyond `MAX_RANGE` are rejected. Limits: flat floor, ball resting on it, box centre ≈ ball centre, lens distortion ignored. The **projection check** below tests these.
* **Field placement** uses the robot pose **at capture time** (PoseHistory), not the latest pose.
* **Tracks** (`BallTracker`) associate by nearest track within `TRACK_GATE` (by id, so two balls in one frame never merge), ignore repeated camera results, expire after `TRACK_EXPIRE`, and become selectable after `TRACK_CONFIRM_HITS`.

## Target selection (`TargetSelector`)

Cost in seconds (lower is better). This is a readable heuristic, **not** an optimal policy:

```
cost = distance to approach pose / SPEED_EST + |turn| / TURN_EST   (travel estimate)
     + W_AGE     * seconds since last seen
     + W_QUALITY * (1 - mean detector score)                         (detector's own score, not a probability)
     + W_FAIL    * failed attempts at this ball
```

Excluded (with the reason logged): unconfirmed tracks, abandoned tracks, balls outside the corridor, approach
poses that are not legal, and paths that leave the corridor. **Retain / replace / abandon:** keep the current
target unless it vanished or became ineligible, or another ball is cheaper by more than `SWITCH_MARGIN`. A ball
that fails more than `MAX_RETRIES` times is abandoned.

*Real example for the portfolio:* take one `collect_select` record from a ROBOT log (field `all` lists every
candidate's cost or exclusion). **NOT YET AVAILABLE.**

## Navigation limits

There is no obstacle sensing, so **no obstacle avoidance is claimed**. Motion is limited to one verified
rectangular corridor (`Collect.CORRIDOR_BLUE`, mirrored for red; placeholder, `CORRIDOR_VERIFIED=false`), and the
robot footprint is kept out of a keep-out circle around the HIVE frame (manual 9.6.1 dimensions + margin).

## Recovery (generated diagram: [diagrams/collection_controller.mmd](diagrams/collection_controller.mmd))

SEARCH → SELECT → APPROACH (Pedro) → FINAL (vision servo) → COLLECT → VERIFY → next / retry / abandon.

* **Exits:** cancel → CANCELLED (stop); time budget → DONE; stale pose → stop and SEARCH.
* **Corrections:** a localization correction ≥ `Loc.REPLAN_THRESHOLD` during APPROACH/FINAL → stop and re-select.
* **Losing the target:** losing it while far → re-select. Near the intake it is *expected* to leave the camera view, so losing it close moves on to COLLECT.
* **Bounces:** a ball that bounces out (sensor present, then absent before the hold time) counts as a failure immediately.

## Test procedure

**Layouts.** Measure at least 4 layouts with a tape (ball positions in field inches, written on the sheet).
Include shifted positions and one difficult but realistic approach. Mark 2 as **tuning** layouts and keep ≥2
**held-out** layouts that are never used while tuning.

1. **Projection check (TRACK_ONLY).** Put balls at 10 tape-measured spots. Run Frosty Adaptive Collection in TRACK_ONLY and compare the `ball_det` fx/fy values with the tape. Report median and worst error per range band, and false detections per minute.
2. **Recordings.** Keep development recordings (used for tuning) separate from evaluation recordings (`logs/raw/dev/` vs `logs/raw/eval/`).
3. **Baseline vs adaptive.** Run the same layout and the same start pose, with the same battery range and code version. Baseline is **Frosty Fixed Collect (baseline)**; adaptive is **Frosty Adaptive Collection** (RUN). Record attempts, **observer-confirmed** pickups (no sensor), time per attempt, total completion time, retries, abandonments, and time-budget expiry. Keep every unsuccessful run.
4. **Fault cases:** failed pickup, a ball removed mid-approach, two balls close together (duplicate detection), occluded camera (stale data), and time-budget expiry.

## Results

| Measure | Fixed (tuning layouts) | Adaptive (tuning) | Fixed (held-out) | Adaptive (held-out) |
|---|---|---|---|---|
| Observer-confirmed pickups / attempts | NOT YET MEASURED | NOT YET MEASURED | NOT YET MEASURED | NOT YET MEASURED |
| Median completion time | NOT YET MEASURED | NOT YET MEASURED | NOT YET MEASURED | NOT YET MEASURED |
| Projection error (median / worst) | n/a | NOT YET MEASURED | n/a | NOT YET MEASURED |
