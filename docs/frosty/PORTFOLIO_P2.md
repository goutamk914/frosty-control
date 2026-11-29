# Portfolio draft: adaptive collection (Control Award)

> DRAFT for the team to rewrite in their own words. Every result below is **NOT YET MEASURED**.

**Challenge.** Balls are not always where a fixed route expects them. Driving through an empty spot wastes AUTO time (30 s, manual 10.4).

**Solution.**
* *Sensors:* Limelight neural detector (balls); Pinpoint odometry; an intake ball sensor (**not yet installed**, so acquisition is currently UNVERIFIED and never counted).
* *Decision:* project each detection to the floor (accounting for ball height and the pose at capture time) → persistent tracks → choose a target by estimated cost in seconds (travel, age, detector score, past failures), with hysteresis → check the corridor and HIVE keep-out → Pedro path → vision-guided final approach → verify → retry or abandon, inside a time budget.
* *Actuators:* drivetrain (through Pedro or our final-approach controller, never both at once) and the intake.

**Library vs ours.** Limelight supplies detections; Pedro follows the straight path we give it. Our code covers
projection, tracking, selection, the corridor, the final approach, verification, recovery and logging.

**Evidence.** A generated state diagram ([diagrams/collection_controller.mmd](diagrams/collection_controller.mmd)) and 20 unit tests on synthetic data.

| Measure | Fixed route | Adaptive |
|---|---|---|
| Observer-confirmed pickups / attempts (held-out layouts) | NOT YET MEASURED | NOT YET MEASURED |
| Median completion time | NOT YET MEASURED | NOT YET MEASURED |
| Ball position error (median / worst) | n/a | NOT YET MEASURED |

A real selection example (from a `collect_select` log record) is to be added after testing.

**Limits.** No obstacle sensing, so no obstacle avoidance is claimed. Only POLLEN is collected (G408). Without an
intake sensor, a pickup is never claimed by the software.

**What we learned / Contributions.** *(students and mentors to fill in; AI assistance credited as in P1)*

*Portfolio created by Team 12096 and Claude (AI assistance credited per competition manual A201).*
