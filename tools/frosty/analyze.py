#!/usr/bin/env python3
"""Analyse Frosty logs and results sheets. Stdlib only; matplotlib optional (plots skipped without it).

  python3 tools/frosty/analyze.py logs/raw/                      # every run in a folder
  python3 tools/frosty/analyze.py run.jsonl --p1-sheet docs/frosty/sheets/p1_trials.csv
  python3 tools/frosty/analyze.py run.jsonl --p3-refs docs/frosty/sheets/p3_reference_poses.csv

Outputs go to tools/frosty/out/<PROVENANCE>_<run>/ (summary.md, CSVs, PNGs). ROBOT, SYNTHETIC and
REPLAY runs are always written to separate folders and labelled; plots of non-ROBOT data carry a
watermark. Comparison tables are computed ONLY from results-sheet rows filled in by people; with no
rows they say NOT YET MEASURED. Nothing here estimates or fills in results.
"""
import argparse
import csv
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frostylog as fl  # noqa: E402

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:  # plots are optional
    plt = None

NOT_MEASURED = "NOT YET MEASURED"


# ----------------------------------------------------------------------------- helpers

def num(v):
    return float(v) if isinstance(v, (int, float)) else float("nan")


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def new_fig(run, title):
    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.set_title("%s\n%s | %s | %s" % (title, run.opmode, run.run_id, run.provenance), fontsize=9)
    if run.provenance != fl.ROBOT:
        fig.text(0.5, 0.5, "%s - NOT ROBOT RESULTS" % run.provenance, ha="center", va="center",
                 fontsize=28, color="red", alpha=0.25, rotation=20)
    return fig, ax


def save(fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ----------------------------------------------------------------------------- summary

def summary(run, out):
    lines = ["# Run %s" % run.run_id, "",
             "* Provenance: **%s**" % run.provenance,
             "* File: `%s`" % run.path,
             "* OpMode: %s" % run.opmode]
    if run.header:
        for k in ("build", "config", "fingerprint", "wall_time"):
            lines.append("* %s: %s" % (k, run.header.get(k)))
    dur = run.t(run.events[-1]) if run.events else 0
    lines.append("* Duration: %.1f s, %d records" % (dur, len(run.events)))
    stats = run.of("loop_stats")
    if stats:
        avg = [num(e.get("avg_ms")) for e in stats]
        mx = [num(e.get("max_ms")) for e in stats]
        dropped = max(int(num(e.get("log_dropped"))) for e in stats)
        lines.append("* Loop time: median of 1 s averages %.1f ms, worst %.1f ms; log records dropped: %d"
                     % (statistics.median(avg), max(mx), dropped))
    blockers = run.of("blocker")
    if blockers:
        lines += ["", "## Blockers recorded at start", ""]
        lines += ["* %s: %s" % (b.get("feature", "?"), b.get("what")) for b in blockers]
    faults = run.of("fault")
    if faults:
        lines += ["", "## Faults", ""]
        lines += ["* t=%.2f s %s: %s" % (run.t(f), f.get("component"), f.get("why")) for f in faults]
    marks = run.of("operator_mark")
    if marks:
        lines += ["", "## Operator marks (human observations)", ""]
        lines += ["* t=%.2f s %s" % (run.t(m), m.get("what")) for m in marks]
    return lines


# ----------------------------------------------------------------------------- Project 1

def project1(run, out):
    lines = []
    states = run.of("shoot_state")
    if not states and not run.of("flywheel"):
        return lines
    lines += ["", "## Project 1 - shooting assist", ""]
    write_csv(os.path.join(out, "p1_transitions.csv"), ["t_s", "source", "from", "to", "reason", "in_state_ms"],
              [[round(run.t(e), 3), e.get("source"), e.get("from"), e.get("to"), e.get("reason"), e.get("in_state_ms")]
               for e in states])
    lines.append("* State transitions: %d (p1_transitions.csv)" % len(states))
    feeds = [e for e in run.of("feed_cmd") if e.get("open")]
    launches = run.of("launch_detected")
    aborts = run.of("feed_abort")
    rec = [num(e.get("tip_to_ready_ms")) for e in run.of("recovery_time")]
    lines.append("* Feed windows opened: %d; flywheel-dip launch events: %d (dips are NOT scoring)"
                 % (len(feeds), len(launches)))
    lines.append("* Feed aborted by readiness loss: %d (committed ball possible in %d)"
                 % (len(aborts), sum(1 for a in aborts if a.get("committed_launch_possible"))))
    if rec:
        lines.append("* Tip-to-ready times (ms): %s" % ", ".join("%.0f" % r for r in rec))
    lines.append("* Driver overrides: %d" % len(run.of("driver_override")))
    if plt is None:
        return lines
    fw = run.of("flywheel")
    if fw:
        fig, ax = new_fig(run, "Flywheel measured speed with feed and launch events")
        ax.plot([run.t(e) for e in fw], [num(e.get("v")) for e in fw], lw=1, label="measured (ticks/s)")
        rs = [num(e.get("ready_speed")) for e in fw]
        if not all(math.isnan(r) for r in rs):
            ax.plot([run.t(e) for e in fw], rs, "--", lw=1, label="ready speed (config)")
        opens = run.of("feed_cmd")
        start = None
        for e in opens:
            if e.get("open"):
                start = run.t(e)
            elif start is not None:
                ax.axvspan(start, run.t(e), color="orange", alpha=0.25)
                start = None
        for e in launches:
            ax.axvline(run.t(e), color="red", lw=0.8)
        ax.set_xlabel("time since run start (s)")
        ax.set_ylabel("ticks/s")
        ax.legend(loc="lower right", fontsize=8, title="orange = stopper open, red = flywheel dip")
        save(fig, os.path.join(out, "p1_flywheel.png"))
    ticks = run.of("assist_tick")
    if ticks:
        fig, ax = new_fig(run, "Aim error and feed permission")
        ax.plot([run.t(e) for e in ticks], [num(e.get("aim_err_deg")) for e in ticks], ".", ms=3, label="aim error (deg)")
        ax2 = ax.twinx()
        ax2.step([run.t(e) for e in ticks], [1 if e.get("permitted") else 0 for e in ticks], where="post",
                 color="green", lw=1, label="feed permitted")
        ax2.set_ylim(-0.1, 1.5)
        ax.set_xlabel("time since run start (s)")
        ax.set_ylabel("deg (CCW +)")
        ax.legend(loc="upper left", fontsize=8)
        ax2.legend(loc="upper right", fontsize=8)
        save(fig, os.path.join(out, "p1_aim_permission.png"))
    return lines


def p1_table(sheet):
    rows = fl.read_csv_rows(sheet)
    lines = ["", "## Project 1 - baseline vs assisted (from human-annotated results sheet)", ""]
    if not rows:
        return lines + [NOT_MEASURED + " - %s has no trial rows." % (sheet or "no sheet given")]
    lines += ["| mode | valid trials | excluded | scored | launched | wrong feed permissions | unneeded inhibits |"
              " median tip->ready (s) |", "|---|---|---|---|---|---|---|---|"]
    for mode in sorted({r.get("mode", "").strip() for r in rows}):
        rs = [r for r in rows if r.get("mode", "").strip() == mode]
        valid = [r for r in rs if r.get("excluded", "N").strip().upper() != "Y"]
        yes = lambda k: sum(1 for r in valid if r.get(k, "").strip().upper() == "Y")
        tips = [float(r["time_tip_to_ready_s"]) for r in valid if (r.get("time_tip_to_ready_s") or "").strip()]
        lines.append("| %s | %d | %d | %d of %d | %d of %d | %d | %d | %s |" % (
            mode, len(valid), len(rs) - len(valid), yes("scored"), len(valid), yes("launched"), len(valid),
            yes("wrong_feed_permission"), yes("unneeded_inhibit"),
            "%.2f" % statistics.median(tips) if tips else "-"))
    return lines


# ----------------------------------------------------------------------------- Project 2

def project2(run, out):
    dets = [e for e in run.of("ball_det") if e.get("ok")]
    paths = run.of("collect_path")
    if not dets and not paths and not run.of("collect_state"):
        return []
    lines = ["", "## Project 2 - adaptive collection", ""]
    sel = run.of("collect_select")
    write_csv(os.path.join(out, "p2_selections.csv"),
              ["t_s", "track", "decision", "cost_s", "travel_s", "age_pen", "qual_pen", "fail_pen", "all_candidates"],
              [[round(run.t(e), 3), e.get("track"), e.get("decision"), e.get("cost_s"), e.get("travel_s"),
                e.get("age_pen"), e.get("qual_pen"), e.get("fail_pen"), e.get("all")] for e in sel])
    acq = run.of("acq")
    res = {}
    for a in acq:
        res[a.get("result")] = res.get(a.get("result"), 0) + 1
    lines.append("* Detections placed on field: %d; tracks created: %d; selections logged: %d (p2_selections.csv)"
                 % (len(dets), sum(1 for e in run.of("track") if e.get("event") == "new"), len(sel)))
    lines.append("* Attempt outcomes: %s" % (", ".join("%s=%d" % kv for kv in sorted(res.items())) or "none"))
    lines.append("* Abandoned tracks: %d" % sum(1 for e in run.of("track") if e.get("event") == "abandoned"))
    if plt is not None:
        fig, ax = new_fig(run, "Field: robot path, ball observations (by track), planned paths")
        odo = run.of("loc_odom")
        if odo:
            ax.plot([num(e.get("x")) for e in odo], [num(e.get("y")) for e in odo], "k-", lw=0.8, label="odometry pose")
        tracks = sorted({e.get("track") for e in dets})
        for tid in tracks:
            pts = [e for e in dets if e.get("track") == tid]
            ax.plot([num(e.get("fx")) for e in pts], [num(e.get("fy")) for e in pts], "o", ms=3, label="track %s" % tid)
        for p in paths:
            ax.annotate("", xy=(num(p.get("to_x")), num(p.get("to_y"))), xytext=(num(p.get("from_x")), num(p.get("from_y"))),
                        arrowprops=dict(arrowstyle="->", color="blue"))
        ax.set_xlim(0, 144)
        ax.set_ylim(0, 144)
        ax.set_aspect("equal")
        ax.set_xlabel("field x (in)")
        ax.set_ylabel("field y (in)")
        ax.legend(fontsize=6, loc="upper right")
        save(fig, os.path.join(out, "p2_field.png"))
    return lines


def p2_table(sheet):
    rows = fl.read_csv_rows(sheet)
    lines = ["", "## Project 2 - fixed vs adaptive (from results sheet)", ""]
    if not rows:
        return lines + [NOT_MEASURED + " - %s has no trial rows." % (sheet or "no sheet given")]
    lines += ["| mode | layout set | valid trials | observer-confirmed pickups | attempts | retries | abandons |"
              " median completion (s) |", "|---|---|---|---|---|---|---|---|"]
    keys = sorted({(r.get("mode", "").strip(), r.get("layout_set", "").strip()) for r in rows})
    for mode, ls in keys:
        valid = [r for r in rows if r.get("mode", "").strip() == mode and r.get("layout_set", "").strip() == ls
                 and r.get("excluded", "N").strip().upper() != "Y"]
        s = lambda k: sum(int(r[k]) for r in valid if (r.get(k) or "").strip())
        comp = [float(r["completion_s"]) for r in valid if (r.get("completion_s") or "").strip()]
        lines.append("| %s | %s | %d | %d | %d | %d | %d | %s |" % (
            mode, ls, len(valid), s("confirmed_pickups"), s("attempts"), s("retries"), s("abandons"),
            "%.1f" % statistics.median(comp) if comp else "-"))
    return lines


# ----------------------------------------------------------------------------- Project 3

def project3(run, out):
    dec = run.of("loc_decision")
    meas = run.of("loc_meas")
    if not dec and not meas and not run.of("loc_odom"):
        return []
    lines = ["", "## Project 3 - localization", ""]
    reasons = {}
    for d in dec:
        reasons[d.get("reason")] = reasons.get(d.get("reason"), 0) + 1
    for m in meas:
        if not m.get("ok"):
            reasons["solver:" + str(m.get("reason"))] = reasons.get("solver:" + str(m.get("reason")), 0) + 1
    write_csv(os.path.join(out, "p3_reasons.csv"), ["reason", "count"], sorted(reasons.items()))
    applied = [d for d in dec if d.get("applied")]
    lines.append("* Measurements: %d; decisions: %d; applied corrections: %d (p3_reasons.csv)"
                 % (len(meas), len(dec), len(applied)))
    for r, n in sorted(reasons.items()):
        lines.append("  * %s: %d" % (r, n))
    ages = [num(m.get("age_ms")) for m in meas if m.get("ok")]
    if ages:
        lines.append("* Measurement age at evaluation (ms): median %.0f, worst %.0f" % (statistics.median(ages), max(ages)))
    if plt is not None and dec:
        fig, ax = new_fig(run, "Disagreement (measured - predicted at capture) and decisions")
        acc = [d for d in dec if d.get("accepted")]
        rej = [d for d in dec if not d.get("accepted") and d.get("innov_x") is not None]
        ax.plot([run.t(d) for d in acc], [math.hypot(num(d.get("innov_x")), num(d.get("innov_y"))) for d in acc],
                "g.", label="accepted")
        ax.plot([run.t(d) for d in rej], [math.hypot(num(d.get("innov_x")), num(d.get("innov_y"))) for d in rej],
                "rx", label="rejected")
        ax.plot([run.t(d) for d in applied], [math.hypot(num(d.get("corr_x")), num(d.get("corr_y"))) for d in applied],
                "b^", ms=4, label="correction applied")
        ax.set_xlabel("time since run start (s)")
        ax.set_ylabel("inches")
        ax.legend(fontsize=8)
        save(fig, os.path.join(out, "p3_decisions.png"))
    if plt is not None and ages:
        fig, ax = new_fig(run, "Measurement age (capture -> evaluation)")
        ax.hist(ages, bins=30)
        ax.set_xlabel("ms")
        save(fig, os.path.join(out, "p3_latency.png"))
    return lines


def p3_table(refs):
    rows = fl.read_csv_rows(refs)
    lines = ["", "## Project 3 - error against independently measured reference poses", ""]
    if not rows:
        return lines + [NOT_MEASURED + " - %s has no rows." % (refs or "no reference sheet given")]
    lines += ["| estimator | motion | points | median position error (in) | worst position (in) |"
              " median heading error (deg) | worst heading (deg) |", "|---|---|---|---|---|---|---|"]
    for key in sorted({(r.get("estimator", ""), r.get("motion", "")) for r in rows}):
        rs = [r for r in rows if (r.get("estimator", ""), r.get("motion", "")) == key
              and (r.get("est_x") or "").strip() and (r.get("true_x") or "").strip()]
        if not rs:
            continue
        pe = [math.hypot(float(r["est_x"]) - float(r["true_x"]), float(r["est_y"]) - float(r["true_y"])) for r in rs]
        he = [abs((float(r["est_h_deg"]) - float(r["true_h_deg"]) + 180) % 360 - 180) for r in rs
              if (r.get("est_h_deg") or "").strip() and (r.get("true_h_deg") or "").strip()]
        lines.append("| %s | %s | %d | %.2f | %.2f | %s | %s |" % (
            key[0], key[1], len(rs), statistics.median(pe), max(pe),
            "%.1f" % statistics.median(he) if he else "-", "%.1f" % max(he) if he else "-"))
    return lines


# ----------------------------------------------------------------------------- main

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", help=".jsonl files or folders")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
    ap.add_argument("--p1-sheet")
    ap.add_argument("--p2-sheet")
    ap.add_argument("--p3-refs")
    a = ap.parse_args(argv)
    runs = fl.load(a.logs)
    if not runs:
        print("no runs found")
        return 1
    for run in runs:
        out = os.path.join(a.out, "%s_%s" % (run.provenance, run.run_id))
        os.makedirs(out, exist_ok=True)
        lines = summary(run, out) + project1(run, out) + project2(run, out) + project3(run, out)
        with open(os.path.join(out, "summary.md"), "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print("%-9s %s -> %s" % (run.provenance, run.run_id, out))
    tables = p1_table(a.p1_sheet) + p2_table(a.p2_sheet) + p3_table(a.p3_refs)
    with open(os.path.join(a.out, "comparison_tables.md"), "w", encoding="utf-8") as f:
        f.write("# Comparison tables (human-annotated results sheets only)\n" + "\n".join(tables) + "\n")
    print("comparison tables -> %s" % os.path.join(a.out, "comparison_tables.md"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
