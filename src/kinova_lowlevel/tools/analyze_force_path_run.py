#!/usr/bin/env python3
"""
analyze_force_path_run.py — summarise one or more step1_loop hardware runs.

Each argument is a run directory containing the step1_loop.csv written by
step1_loop, and optionally threads.txt (output of `ps -L -o tid,cls,rtprio,psr,comm`
captured during the run). Prints one Markdown table with a column per run, plus
the force events (hand presses) found in each run.

Every number in docs/results/2026-10-15_force_path_hw.md is produced by this
script, so the tables can be regenerated from the raw CSVs.

Usage:
    python3 analyze_force_path_run.py runs/step6_runA1 runs/step6_runA2 runs/step6_runB

Requires: numpy, pandas.
"""

import argparse
import os
import sys

import numpy as np
import pandas as pd

LOOP_PERIOD_US = 1000.0
SLOW_REFRESH_US = 700.0      # threshold used for the 5 Oct baseline as well
PRESS_THRESHOLD_N = 2.0      # |F| above this counts as a force event
PRESS_MIN_CYCLES = 200       # ignore events shorter than 0.2 s


def missed_deadlines(df):
    """Rebuild the loop's absolute-deadline accounting from the logged times.

    step1_loop counts a miss when a cycle ENDS after its absolute deadline and
    then skips ahead to the next free slot. The CSV holds cycle_dt (start to
    start) and e2e (start to end of work), which is enough to replay that rule.
    Returns the list of cycle indices that missed.
    """
    start = np.concatenate(([0.0], np.cumsum(df.cycle_dt_us.values[1:])))
    end = start + df.e2e_us.values
    deadline = 0.0
    misses = []
    for i, t_end in enumerate(end):
        deadline += LOOP_PERIOD_US
        if t_end > deadline:
            misses.append(i)
            while deadline < t_end:
                deadline += LOOP_PERIOD_US
    return misses


def longest_run(mask):
    best = cur = 0
    for v in mask:
        cur = cur + 1 if v else 0
        best = max(best, cur)
    return best


def force_events(df):
    f = df[["f_meas_x", "f_meas_y", "f_meas_z"]]
    mag = np.sqrt((f ** 2).sum(axis=1)).values
    on = (mag > PRESS_THRESHOLD_N).astype(int)
    edges = np.flatnonzero(np.diff(on)) + 1
    if on[0]:
        edges = np.r_[0, edges]
    if on[-1]:
        edges = np.r_[edges, len(on)]
    events = []
    for a, b in zip(edges[::2], edges[1::2]):
        if b - a < PRESS_MIN_CYCLES:
            continue
        seg = f.iloc[a:b]
        peak = seg.iloc[int(np.argmax(mag[a:b]))]
        events.append({
            "t_start_s": a / 1000.0,
            "duration_s": (b - a) / 1000.0,
            "mean": seg.mean().values,
            "peak": peak.values,
        })
    return events


def rt_threads(run_dir):
    path = os.path.join(run_dir, "threads.txt")
    if not os.path.exists(path):
        return "n/a"
    rows = [ln.split() for ln in open(path) if ln.strip() and not ln.lstrip().startswith("TID")]
    ff = [r for r in rows if len(r) >= 4 and r[1] == "FF"]
    cpus = sorted({r[3] for r in ff})
    prios = sorted({r[2] for r in ff})
    return f"{len(ff)} of {len(rows)} (prio {','.join(prios)}, CPU {','.join(cpus)})"


def summarise(run_dir):
    df = pd.read_csv(os.path.join(run_dir, "step1_loop.csv"))
    misses = missed_deadlines(df)
    compute = df.e2e_us - df.work_dt_us          # per cycle, never percentile minus percentile
    dcount = np.diff(df.f_count.values)
    age = df.f_age_us.dropna()

    q = lambda s, p: s.quantile(p)
    row = {
        "Cycles": f"{len(df)}",
        "Missed deadlines": f"{len(misses)}",
        "Seconds with a miss": ", ".join(str(s) for s in sorted({i // 1000 for i in misses})) or "none",
        "HOLD cycles / refused cycles": f"{int((df.hold_reason != 0).sum())} / {int((df.pos_refused_mask != 0).sum())}",
        "work_dt p50 / p99.9 / max [us]": f"{q(df.work_dt_us,.5):.0f} / {q(df.work_dt_us,.999):.0f} / {df.work_dt_us.max():.0f}",
        f"Refresh() > {SLOW_REFRESH_US:.0f} us [cycles]": f"{int((df.work_dt_us > SLOW_REFRESH_US).sum())}",
        "Compute (e2e - work_dt) p50 / p99.9 [us]": f"{q(compute,.5):.1f} / {q(compute,.999):.1f}",
        "cycle_dt p50 / p99.9 / max [us]": f"{q(df.cycle_dt_us[1:],.5):.0f} / {q(df.cycle_dt_us[1:],.999):.0f} / {df.cycle_dt_us[1:].max():.0f}",
        "Max gap [deg]": f"{df.max_gap_deg.max():.3f}",
        "Force samples received": f"{int(df.f_count.iloc[-1])}",
        "Cycles with a new force sample": f"{100.0 * df.f_fresh.mean():.1f} %",
        "Longest run of stale cycles": f"{longest_run(dcount == 0)}",
        "Cycles where 2 samples arrived (older overwritten)": f"{int((dcount >= 2).sum())}",
        "Force age p50 / p99.9 / max [us]": f"{q(age,.5):.0f} / {q(age,.999):.0f} / {age.max():.0f}",
        "Force noise, first 5 s, std x/y/z [N]": " / ".join(f"{df[c][:5000].std():.2f}" for c in ("f_meas_x", "f_meas_y", "f_meas_z")),
        "Real-time threads (ps)": rt_threads(run_dir),
    }
    return row, force_events(df)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run directories containing step1_loop.csv")
    args = ap.parse_args()

    names = [os.path.basename(os.path.normpath(r)) for r in args.runs]
    results = [summarise(r) for r in args.runs]

    keys = list(results[0][0].keys())
    print("| Metric | " + " | ".join(names) + " |")
    print("|---|" + "---|" * len(names))
    for k in keys:
        print(f"| {k} | " + " | ".join(r[0][k] for r in results) + " |")

    for name, (_, events) in zip(names, results):
        print(f"\nForce events in {name} (|F| > {PRESS_THRESHOLD_N} N, >= {PRESS_MIN_CYCLES / 1000:.1f} s):")
        if not events:
            print("  none")
            continue
        print("| # | Start [s] | Duration [s] | Mean fx / fy / fz [N] | Peak fx / fy / fz [N] |")
        print("|---|---|---|---|---|")
        for i, e in enumerate(events, 1):
            m = " / ".join(f"{v:+.1f}" for v in e["mean"])
            p = " / ".join(f"{v:+.1f}" for v in e["peak"])
            print(f"| {i} | {e['t_start_s']:.1f} | {e['duration_s']:.1f} | {m} | {p} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
