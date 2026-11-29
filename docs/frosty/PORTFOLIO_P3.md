# Portfolio draft: confidence-aware localization (Control Award)

> DRAFT for the team to rewrite in their own words. Every result below is **NOT YET MEASURED**.

**Challenge.** Odometry drifts, and every feature (Pedro paths, aiming, ball placement) depends on the pose.
BIOBUZZ has no fixed AprilTags: all of them ride on the tipping HIVE.

**Solution.**
* *Sensors:* Pinpoint odometry; Limelight AprilTags, used **only while that HIVE is at rest** and only with the tag positions measured for that rest state.
* *Decision:* compare the camera's position fix with where odometry thought the robot was **when the image was captured**. A gate either accepts the fix or rejects it with exactly one reason: stale, duplicate, out of field, tags disagree, bad height, robot moving, or too far from odometry. Large errors go through a separate, driver-requested relocalization that requires the robot to be still. An accepted fix moves the current pose by a fixed fraction of the disagreement. Position only: the camera's heading is not used until it is verified.
* *Actuators:* none directly. The corrected pose is written once and used by everything.

**Library vs ours.** goBILDA/Pedro supply odometry; Limelight supplies tag-relative camera poses. Our code covers
the capture-time comparison, the gate, the correction, the double-application guard, replay, and logging.

**Evidence.** 14 unit tests on synthetic data, plus a replay tool that re-runs the same recorded fixes through
odometry-only and corrected estimators.

| Estimator | Median position error | Worst | Median heading error | Worst |
|---|---|---|---|---|
| Odometry only | NOT YET MEASURED | | | |
| Corrected | NOT YET MEASURED | | | |

Truth comes from tape-measured reference spots, never from the estimate itself.

**Limits.** The tag map per HIVE rest state is not measured yet, so the feature is off. Heading correction is
disabled.

**What we learned / Contributions.** *(students and mentors to fill in; AI assistance credited as in P1)*

*Portfolio created by Team 12096 and Claude (AI assistance credited per competition manual A201).*
