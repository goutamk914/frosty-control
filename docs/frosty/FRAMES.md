# Frames, units, headings, time

Source of truth: `frosty/core/Frames.java`, `frosty/vision/VisionFrame.java`, `frosty/core/MonoClock.java`.

## Frames

```mermaid
flowchart LR
  F["FIELD (Pedro)<br/>inches, origin at a field corner<br/>x,y in 0..144<br/>heading rad, 0 = +X, CCW +"]
  R["ROBOT<br/>origin at rotation center<br/>+x forward, +y left, CCW +"]
  C["CAMERA (Limelight)<br/>tx deg: + = target RIGHT<br/>ty deg: + = target ABOVE"]
  T["TAG (frosty convention)<br/>+X right, +Y up, +Z out of face<br/>UNVERIFIED mapping from Limelight"]
  F -- "robot pose (Pinpoint via Pedro)" --> R
  R -- "camera mount: fwd, left, height, yaw, pitch (MEASURE)" --> C
  T -- "lens position in tag frame" --> C
  F -- "tag pose per HIVE rest state (UNMEASURED)" --> T
```

| Quantity | Frame | Unit | Sign |
|---|---|---|---|
| Robot pose used by everything | FIELD | in, rad | heading CCW + |
| Drive commands | ROBOT | power | forward +, left +, CCW + |
| Aim error | ROBOT | deg | + = target is to the LEFT, so turn CCW |
| Limelight tx / ty | CAMERA | deg | tx + = right, ty + = up |
| Ball position | ROBOT, then FIELD | in | |
| Flywheel speed | motor encoder | ticks/s | as read by `getVelocity()` |

* **Robot-frame bearing from tx** is `-tx` (`Frames.bearingFromTx`).
* **Heading errors** always use `Angles.diff(to, from)`, wrapped to (-180°, 180°], so a target across the ±180° seam is reached the short way. Unit tests cover the seam.
* **Field corner and axes:** they come from the team's existing `FieldPositions` (blue side, mirrored at x = 72 for red). They have NOT been checked against the BIOBUZZ field drawings (manual 9.4, figures 9-4/9-5). This is listed in [UNRESOLVED.md](UNRESOLVED.md).
* **The DECODE FTC→Pedro conversion** (`Frames.ftcToField`) is used only for logging and is unverified for BIOBUZZ.

## Fixed vs moving references

BIOBUZZ has **no fixed AprilTags**. All 16 tags (IDs 30–45, manual 9.9) are on the bottoms of the HIVE CELLS, and the CELLS tip. A tag is used as a landmark only while its HIVE is READY (at rest), and only with the field pose for that specific rest state (`TagFieldMap`). That map is currently empty, so no camera pose is produced.

## Time

* **Control time** is `System.nanoTime()` on the Control Hub (`MonoClock`). It is monotonic and only meaningful as differences on the hub.
* **The Limelight's own timestamp** (`LLResult.getTimestamp()`) uses the camera's clock. It is used **only** to detect a duplicate result, never as a time.
* **`LLResult.getControlHubTimeStampNanos()` is NOT monotonic.** The installed SDK 12.0 bytecode computes it as `currentTimeMillis * 1e6`, so it is never used.
* **Capture time** is estimated as `read time − staleness − captureLatency − targetingLatency − transportLatency`, all in ms, and computed once in `VisionFrame`. Staleness is the SDK's `currentTimeMillis()` difference since receipt, which is fine over a few ms. Transport latency is a constant that must be measured (currently 0, PROVISIONAL).
* **Capture-time lookups.** Camera measurements are compared with odometry from `PoseHistory.at(captureNanos)`. Ball detections are placed on the field the same way. After a correction is applied, the history is shifted so a later, older-captured frame is not corrected twice.
