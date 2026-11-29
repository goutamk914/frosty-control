# Log schema (`.jsonl`, one JSON object per line)

Written by `frosty/log/EventLog.java` through `JsonlFileSink` on a background thread. There is no file I/O on the loop thread. If the queue is full, records are dropped (never blocked on) and counted; the next record carries `dropped_before`.

## Envelope (every record)

| field | meaning |
|---|---|
| `t_ns` | hub monotonic time (`System.nanoTime`), comparable only within one run |
| `run` | run id `R<yyyyMMdd-HHmmss>-<hex>`; `REPLAY-of-...` for replays; `SYNTH-...` for synthetic fixtures |
| `seq` | record number within the run |
| `type` | one of the types below |

NaN and infinity are written as `null`.

## Run-level

| type | fields |
|---|---|
| `header` | `opmode, build, config, fingerprint, wall_time` (the only wall-clock value), `clock, data` (`ROBOT` / `SYNTHETIC`), `params[]` (`n, v, u, s` = name, value, unit, status) |
| `loop_stats` | once per second: `avg_ms, max_ms, loops, log_dropped, log_pending` |
| `feature` / `blocker` | `feature, enabled` / `feature, what`: why a feature is off |
| `owner` | `actuator, from, to`: every ownership change |
| `command_denied` | `actuator, caller, owner`: a non-owner tried to command (logged once per pair) |
| `operator_mark` | `what`: a human observation entered with a button (ground truth) |
| `fault` | `source, component, why` |
| `start_pose`, `end` | start pose and its source; end reason |

## Vision

| type | fields |
|---|---|
| `pipeline_switch` | `to, gen, owner, sent` |
| `vision_frame` (Vision Capture only) | `pipeline, gen, stamp, capture_ns, staleness_ms, cap_lat_ms, targ_lat_ms, tag_ids[], tag_tx[], tag_ty[], balls` |
| `snapshot` | `name, ok, pipeline, last_stamp`: Limelight snapshot saved on the camera |
| `hive_frame` | `hive, capture_ns, stamp, side, tags, tx, ty, evidence`: each new frame containing that HIVE's tags |
| `hive_state` | `hive, from, to, why, frames, consistent_ms` |

## Project 1

| type | fields |
|---|---|
| `shoot_state` | `source, from, to, reason, in_state_ms` |
| `assist_tick` | 20 Hz while engaged: `state, aim_err_deg, target_valid, hive, fly_ready, conditions_met, permitted, turn, stopper_open` |
| `feed_permission` | on change: `permitted, inhibits, aim_err_deg, hive` |
| `feed_cmd` | `open` true: `window`; `open` false: `open_ms` |
| `feed_abort` | `inhibits, stopper_open_ms, committed_launch_possible` |
| `recovery_time` | `tip_to_ready_ms` |
| `driver_override` | `stick` |
| `flywheel` | 50 Hz: `v` (ticks/s), `ready_speed, ready, feed_open` |
| `launch_detected` | `baseline, v, dip, n_in_window, note`: flywheel dip, **not** proof of scoring |
| `flywheel_window`, `calib_input` | calibration OpMode statistics and inputs |

## Project 2

| type | fields |
|---|---|
| `ball_det` | `capture_ns, stamp, tx, ty, area, cls, score, pose_x/y/h_deg` (pose at capture), `ok, reason` or `rx, ry, range, fx, fy, track` |
| `ball_frame_skipped` | `reason` (`no_pose_at_capture`), `capture_ns` |
| `track` | `event` (`new`/`expired`/`failed`/`abandoned`/`removed`), `id`, details |
| `collect_select` | `track, decision` (`initial`/`retained`/`replaced`/`current_lost`/`none`), `cost_s, travel_s, age_pen, qual_pen, fail_pen, all` (every candidate's cost or exclusion reason) |
| `collect_path` | `path, track, from_x/y/h_deg, to_x/y/h_deg` |
| `collect_state` | `from, to, reason, track, path` |
| `collect_start`, `collect_config` | `mode` (CONFIRMED/UNVERIFIED), alliance, requested/effective mode |
| `acq` | `track, result` (`CONFIRMED`/`FAILED`/`NOT_VERIFIED`), `why`/`note` |
| `baseline_leg`, `baseline_end` | fixed-route baseline progress |

## Project 3

| type | fields |
|---|---|
| `loc_odom` | 50 Hz: `x, y, h_deg, speed, turn_dps, off_x, off_y, off_h_deg`. Raw odometry = pose − off |
| `loc_meas` | `seq, ok`; if ok: `capture_ns, receipt_ns, age_ms, stamp, x, y, h_deg, tags[], dist_in, spread_in, z_in, heading_observable`; else `reason` |
| `loc_decision` | `meas_seq, mode, reason, accepted, reloc, applied, speed, turn_dps, innov_x/y/h_deg, corr_x/y/h_deg, pred_x/y/h_deg, pose_x/y/h_deg` |
| `loc_reloc_request`, `diag_mode` | relocalization request; diagnostic mode chosen vs effective |
