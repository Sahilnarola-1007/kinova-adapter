#!/usr/bin/env python3
"""
analyze_hold_wipe_run.py — summarise step1_loop hardware runs in hold, wipe or free mode.

Each argument is a run directory containing the step1_loop.csv written by step1_loop. For
each run it prints the loop timing, the guard counts and the normal force f_n over three
windows, so a results document can pick the one that fits the run:

  settled      first cycle with f_n >= SETTLED_FROM_N, to the end of the run
  last 10 s    the last LAST_WINDOW_CYCLES cycles, with 1 s means and a linear slope, which
               shows whether the force was still moving when the run ended
  tangential   first to last cycle with any tangential command (vx, vy, wx, wy, wz) non-zero;
               the wipe stroke, absent in a pure hold

The windows are fixed rules, not chosen per run. Time is cycle index / 1 kHz from the start
of the run. Interventions and the overload flag are not in the CSV; they are in the run's
own summary.txt.

With --presses it instead lists the force events of a run (hand presses), measured from the
run's median force, for runs whose sensor was not zeroed.

Every number in docs/results/2026-10-19_hw_hold_wipe.md is produced by this script; the
outputs are kept as analysis.txt and, for the sign check, summary.txt beside each run.

Usage:
    python3 analyze_hold_wipe_run.py RUN_DIR [RUN_DIR ...]
    python3 analyze_hold_wipe_run.py --presses RUN_DIR

Requires: numpy. The tilt line also needs the kinova_py binding (workspace sourced).
"""

import argparse
import os
import sys

import numpy as np

LOOP_PERIOD_US = 1000.0
SETTLED_FROM_N = 4.9          # [N] start of the settled window, 0.1 N below the 5 N hold
LAST_WINDOW_CYCLES = 10000    # 10 s
PRESS_THRESHOLD_N = 2.0       # |F - median| above this counts as a force event
PRESS_MIN_CYCLES = 200        # ignore events shorter than 0.2 s
TANGENTIAL = ("vx", "vy", "wx", "wy", "wz")
TOOL_OFFSET_M = 0.113                          # flange to tool end, the runs' tool
TASK_NORMAL_BASE = np.array([0.0, 0.0, -1.0])  # task +z in BASE, as each run printed it
TILT_EVERY_CYCLES = 100


def load(run_dir):
    return np.genfromtxt(os.path.join(run_dir, "step1_loop.csv"), delimiter=",", names=True)


def missed_deadlines(L):
    """Replay step1_loop's absolute-deadline rule: a miss is a cycle that ENDS after its
    deadline, after which the loop skips to the next free slot."""
    start = np.concatenate(([0.0], np.cumsum(L["cycle_dt_us"][1:])))
    end = start + L["e2e_us"]
    deadline, misses = 0.0, 0
    for t_end in end:
        deadline += LOOP_PERIOD_US
        if t_end > deadline:
            misses += 1
            while deadline < t_end:
                deadline += LOOP_PERIOD_US
    return misses


def normal_tilt_deg(L, contact, every=TILT_EVERY_CYCLES):
    """Largest angle between the task normal and the tool z axis over the contact cycles.

    f_n is the force along the task normal, so it mixes in the tool x/y force only through
    this angle. Needs the kinova_py binding for computeFK on the logged joints; without it
    the line reads n/a.
    """
    try:
        import kinova_py
    except ImportError:
        return "n/a (kinova_py not importable)"
    kin = kinova_py.KinovaKinematics(TOOL_OFFSET_M)
    worst = 0.0
    for i in np.flatnonzero(contact)[::every]:
        q = np.radians([L[f"q_meas_deg{j}"][i] for j in range(7)])
        u = kin.getRotation(kin.computeFK(list(q))).T @ TASK_NORMAL_BASE
        worst = max(worst, float(np.hypot(u[0], u[1])))
    return f"{np.degrees(np.arcsin(worst)):.2f} deg (every {every}th contact cycle)"


def stats(f_n, contact, a, b):
    w = f_n[a:b]
    return (f"cycles {a}-{b - 1} ({(b - a) / 1000:.1f} s): f_n mean {w.mean():.3f} "
            f"std {w.std():.3f} min {w.min():.3f} max {w.max():.3f} N, "
            f"in contact {100.0 * contact[a:b].mean():.2f} %")


def summarise(run_dir):
    L = load(run_dir)
    n = len(L)
    f_n, contact = L["f_n"], L["in_contact"] > 0
    age = L["f_age_us"][np.isfinite(L["f_age_us"])]
    compute = L["e2e_us"] - L["work_dt_us"]
    p = np.percentile

    out = [f"Run {os.path.basename(os.path.normpath(run_dir))}: {n} cycles",
           f"  f_des values [N]: {', '.join(f'{v:g}' for v in np.unique(L['f_des']))}",
           f"  missed deadlines (replayed): {missed_deadlines(L)}",
           f"  Refresh() round trip (work_dt) p50 / p99.9: "
           f"{p(L['work_dt_us'], 50):.0f} / {p(L['work_dt_us'], 99.9):.0f} us",
           f"  own compute (e2e - work_dt) p50 / p99.9: "
           f"{p(compute, 50):.1f} / {p(compute, 99.9):.1f} us",
           f"  cycle_dt p50 / p99.9: {p(L['cycle_dt_us'][1:], 50):.0f} / "
           f"{p(L['cycle_dt_us'][1:], 99.9):.0f} us",
           f"  force age p50 / p99.9 / max: {p(age, 50):.0f} / {p(age, 99.9):.0f} / "
           f"{age.max():.0f} us",
           f"  HOLD cycles: {int((L['hold_reason'] != 0).sum())}, position-refused cycles: "
           f"{int((L['pos_refused_mask'] != 0).sum())}, max gap {L['max_gap_deg'].max():.3f} deg",
           f"  cycles in contact: {int(contact.sum())}"]

    if contact.any():
        i0 = int(np.flatnonzero(contact)[0])
        out.append(f"  first contact: cycle {i0} ({i0 / 1000:.3f} s)")
        out.append(f"  max f_n after first contact: {f_n[i0:].max():.3f} N")
        f_xy = np.hypot(L["f_meas_x"], L["f_meas_y"])[contact]
        out.append(f"  |F_xy| (tool x/y) in contact p50 / max: {np.median(f_xy):.2f} / "
                   f"{f_xy.max():.2f} N")
        out.append(f"  task normal off tool z in contact, max: {normal_tilt_deg(L, contact)}")

        reached = np.flatnonzero(f_n[i0:] >= SETTLED_FROM_N)
        if len(reached):
            out.append(f"  settled (f_n >= {SETTLED_FROM_N} N -> end): "
                       + stats(f_n, contact, i0 + int(reached[0]), n))
        else:
            out.append(f"  settled: f_n never reached {SETTLED_FROM_N} N")

        a = n - LAST_WINDOW_CYCLES
        slope = np.polyfit(np.arange(a, n) / 1000.0, f_n[a:], 1)[0]
        means = " ".join(f"{f_n[k:k + 1000].mean():.2f}" for k in range(a, n, 1000))
        out.append(f"  last 10 s: " + stats(f_n, contact, a, n))
        out.append(f"    1 s means [N]: {means}; linear slope {slope:+.4f} N/s")

    moving = np.zeros(n, dtype=bool)
    for c in TANGENTIAL:
        moving |= L[c] != 0
    if contact.any() and moving.any():
        idx = np.flatnonzero(moving)
        a, b = int(idx[0]), int(idx[-1]) + 1
        peak = " ".join(f"{c} {np.abs(L[c][a:b]).max():g}" for c in TANGENTIAL)
        out.append(f"  tangential: " + stats(f_n, contact, a, b))
        out.append(f"    max |command| in window: {peak}")
    return "\n".join(out)


def presses(run_dir):
    L = load(run_dir)
    f = np.column_stack([L["f_meas_x"], L["f_meas_y"], L["f_meas_z"]])
    base = np.median(f, axis=0)
    d = f - base
    mag = np.linalg.norm(d, axis=1)
    on = np.r_[0, (mag > PRESS_THRESHOLD_N).astype(int), 0]
    starts = np.flatnonzero(np.diff(on) == 1)
    ends = np.flatnonzero(np.diff(on) == -1)

    out = [f"Run {os.path.basename(os.path.normpath(run_dir))}: {len(L)} cycles, "
           f"f_des values [N]: {', '.join(f'{v:g}' for v in np.unique(L['f_des']))}",
           f"Median force, the reference for every event [N, tool frame as published]: "
           f"{base[0]:+.3f} {base[1]:+.3f} {base[2]:+.3f}",
           f"Force events: |F - median| > {PRESS_THRESHOLD_N} N for >= "
           f"{PRESS_MIN_CYCLES / 1000:.1f} s",
           "| # | Start [s] | Duration [s] | Mean dfx / dfy / dfz [N] | Peak dfx / dfy / dfz [N] |",
           "|---|---|---|---|---|"]
    k = 0
    for a, b in zip(starts, ends):
        if b - a < PRESS_MIN_CYCLES:
            continue
        k += 1
        m = " / ".join(f"{v:+.1f}" for v in d[a:b].mean(axis=0))
        pk = " / ".join(f"{v:+.1f}" for v in d[a + int(np.argmax(mag[a:b]))])
        out.append(f"| {k} | {a / 1000:.1f} | {(b - a) / 1000:.1f} | {m} | {pk} |")
    if k == 0:
        out.append("none")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run directories containing step1_loop.csv")
    ap.add_argument("--presses", action="store_true", help="list force events instead")
    args = ap.parse_args()
    fn = presses if args.presses else summarise
    print("\n\n".join(fn(r) for r in args.runs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
