# Results sheets (blank)

Fill these in by hand during physical tests. `tools/frosty/analyze.py` builds the comparison tables **only**
from these rows. Leave a sheet empty and every table says NOT YET MEASURED.

| Sheet | One row per | Notes |
|---|---|---|
| `p1_trials.csv` | shot trial | `mode` = baseline / assisted. `launched`, `scored` and the other Y/N columns are filled in by the **observer**. `log_file` = robot log for the trial. |
| `p2_trials.csv` | collection run | `mode` = fixed / adaptive. `layout_set` = tuning / heldout. `confirmed_pickups` is counted by the observer (Frosty has no sensor). |
| `p3_reference_poses.csv` | reference point visit | `estimator` = odometry / corrected / replay-odometry / replay-corrected. `motion` = stationary / drive-return / turn / occlusion / moving. |
| `reference_points.csv` | taped reference spot | Measured once from the field walls. |

Rules: include every valid trial. If you exclude one, set `excluded` = Y and write the reason. Never edit a
row after the analysis is run. If something was wrong, add a new row with a note instead. Pilot trials go in
with `trial_id` starting `PILOT-` and are reported separately. Rows whose `trial_id` starts with `EXAMPLE` are
ignored by the analysis.
