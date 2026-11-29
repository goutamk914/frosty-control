# Portfolio draft: HIVE-aware shooting assist (Control Award)

> DRAFT for the team to rewrite in their own words. Every result below is **NOT YET MEASURED**.
> Fill in the contribution section truthfully before using any of this.

**Challenge.** The HIVE tips once enough POLLEN/NECTAR lands in the up-facing CELL (manual 9.6, 10.5.1). A
ball fed during a tip is wasted, and drivers have to judge flywheel speed and aim by eye.

**Solution (sensors → decision → actuators).**
* *Sensors:* Limelight 3A AprilTags on the CELL bottoms (IDs 30–45); flywheel motor encoder (measured speed); Pinpoint odometry (rotation since the camera frame).
* *Decision:* a state machine (MANUAL → ACQUIRE → ALIGN → READY → FEED → RECOVER, plus FAULT). Feeding is allowed only when the target is fresh, the HIVE has been consistently at rest, aim is within tolerance (with hysteresis), the measured flywheel speed is in band, and all of these have held for a dwell.
* *Actuators:* robot rotation only (the driver keeps translation), the stopper servo and the intake. Releasing the trigger or touching the turn stick returns control at once.

**What the library does vs what we built.** The FTC SDK and Limelight supply tag detections and motor velocity.
Pedro supplies the odometry localizer. Our code includes:
* the HIVE-state logic (temporal consistency, never treating a missed frame as a tip)
* the readiness rule
* the state machine and safe feed abort
* flywheel-dip launch detection
* the logging and analysis tools.

**How we know (evidence).** [diagrams/shooting_assist.mmd](diagrams/shooting_assist.mmd) is generated from the
code. 21 unit tests on synthetic inputs cover tips, dropouts, overrides and bounded feeding. Physical results:

| Measure | Baseline (qual1main) | Assisted |
|---|---|---|
| Scored / attempts | NOT YET MEASURED | NOT YET MEASURED |
| Wrong feed permissions during tips | NOT YET MEASURED | NOT YET MEASURED |
| Median tip → ready (s) | NOT YET MEASURED | NOT YET MEASURED |

Figures to add after testing (from `tools/frosty/analyze.py` on ROBOT logs only): flywheel speed with feed
windows and dips; aim error and feed permission over time; annotated real camera snapshots.

**Reliability and limits.** Without a camera, the HIVE state cannot be observed and the assist does not feed.
The visible-cluster idea is a hypothesis that is being tested. A feed command is not a launch, and a flywheel dip
is not a score.

**What we learned.** *(students: write this yourselves after testing)*

**Contributions.** Students: *(names and first initials, what each person did)*. Mentors: *(what each mentor
did)*. AI assistance: the code, tests, tools and this draft were generated with Claude (Anthropic) from the
team's requirements and reviewed by *(who)*. Students did not independently author the generated code.

*Portfolio created by Team 12096 and Claude (AI assistance credited per competition manual A201).*
