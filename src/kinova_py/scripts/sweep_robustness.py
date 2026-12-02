"""Robustness sweep: does the adapter hold the commanded force across contact stiffness and reflex gain?

Runs run_surface.py once per (solref stiffness, reflex kp) cell, ki = 0, no wipe window, and
holds the force for SETTLE_CAP_S + VERDICT_WINDOW_S after first contact.

Settling. The settle instant t_s is the first time, at least SETTLE_WINDOW_S after first
contact, at which the window [t_s - SETTLE_WINDOW_S, t_s] has a least-squares f_n slope of
magnitude below SETTLE_SLOPE_N_PER_S and a maximum |vz| below SETTLE_VZ_M_PER_S, where vz is
the reflex's task-z velocity command as logged. If no t_s is found by first contact +
SETTLE_CAP_S, the cell has not settled. Settle time = t_s - first contact.

The verdict window is [t_s, t_s + VERDICT_WINDOW_S]. Each cell is classified in this order:

  1. UNSTABLE          abort, overload latch, any NaN, or peak |f_n| over the WHOLE run above
                       UNSTABLE_PEAK_N
  2. not settled:      UNSTABLE if the last VERDICT_WINDOW_S before first contact + SETTLE_CAP_S
                       has std above UNSTABLE_STD_N or more than UNSTABLE_FLIPS sign changes of
                       df/dt; otherwise NOT SETTLED, with no further judgement
  3. settled, from the verdict window:
     UNSTABLE          window std above UNSTABLE_STD_N, or more than UNSTABLE_FLIPS sign
                       changes of df/dt in the window
     CONVERGED         |mean - f_des| <= CONVERGED_TOL_N and std <= CONVERGED_STD_N
     DID NOT CONVERGE  neither of the above, and |slope| > DRIFT_SLOPE_N_PER_S pointing toward f_des
     STUCK             everything else: flat, at the wrong value

A quantity within NEAR_FRAC of a threshold is reported with its side and margin, since a
verdict that close is not robust to the threshold choice.

df/dt sign changes are counted on FLIP_BLOCK_S block means of the logged f_n, with zero
differences skipped: f_n is logged to 1e-6 N, so a flat hold is mostly exact zeros, and the
block means keep sample-level numerical noise from reading as chatter.

Also reported per cell: the time from first contact to the first sample with
|f_n - f_des| <= WITHIN_TOL_N, and the peak f_n between first contact and unloadStart.
unloadStart comes from the source's schedule (first contact + settle_s + hold_after_s, as
written by run_surface.py).

Achieved stiffness is mean f_n / mean penetration over the verdict window. With more than one
contact point it is an EFFECTIVE stiffness of the whole contact patch.

Usage: python3 sweep_robustness.py [--out-dir DIR]
Each cell writes log.csv, summary.json and stdout.txt under DIR/k_<k>_kp_<kp>/; the sweep
writes DIR/sweep_results.json.
"""

import argparse
import datetime
import json
import math
import os
import subprocess
import sys

import numpy as np

import kinova_py as kp
from plot_run import fit_exp_rise
from run_surface import AFTER_UNLOAD_S, DEFAULT_RUNS_DIR, NO_CONTACT_S

# Grid. Each solref stiffness (direct form) carries the contact stiffness it achieves at the
# 5 N hold, as measured by calibrate_contact.py [N/m]; that value is the reference for the
# stiffness-shift check.
SOLREF_GRID = [(0.5, 395.0), (2.0, 1288.0), (7.5, 3935.0), (20.0, 7732.0)]
KP_GRID = [0.0001, 0.0003, 0.001, 0.003]     # [m/s per N]
KI = 0.0                                     # [m/s per N.s], passed explicitly to every cell

SETTLE_WINDOW_S = 2.0         # [s] sliding window of the settle test
SETTLE_SLOPE_N_PER_S = 0.005  # |f_n slope| below this ...
SETTLE_VZ_M_PER_S = 1e-5      # ... and max |vz| below this (0.01 mm/s) = settled
SETTLE_CAP_S = 300.0          # [s] after first contact; no settle by then = NOT SETTLED
WITHIN_TOL_N = 0.1            # [N] band for the time-to-within report
RUN_MARGIN_S = 5.0            # [s] on top of the longest a cell can need, for --max-cycles

VERDICT_WINDOW_S = 2.0      # [s] from the settle instant
FLIP_BLOCK_S = 0.05         # [s] block length for the df/dt sign changes

UNSTABLE_PEAK_N = 15.0
UNSTABLE_STD_N = 0.5
UNSTABLE_FLIPS = 4
CONVERGED_TOL_N = 0.25
CONVERGED_STD_N = 0.10
DRIFT_SLOPE_N_PER_S = 0.02
NEAR_FRAC = 0.10            # report a quantity within 10 % of its threshold
STIFFNESS_SHIFT_FRAC = 0.10 # report achieved stiffness more than 10 % off the calibration

CHANGES_PRINTED = 20        # n_contacts changes printed per cell; all of them go to the JSON


def settle_index(f_n, vz, i_contact, i_cap, n, dt):
    """Index i of the settle instant, or None.

    i is the first sample in [i_contact + n - 1, i_cap] whose trailing window of n samples,
    [i - n + 1, i], starts no earlier than first contact and has a least-squares f_n slope of
    magnitude below SETTLE_SLOPE_N_PER_S and max |vz| below SETTLE_VZ_M_PER_S. The slope of
    every window comes from running sums, in sample units, then divided by dt.
    """
    first = i_contact + n - 1
    if i_cap < first:
        return None
    f = f_n[i_contact:i_cap + 1].astype(float)
    j = np.arange(len(f), dtype=float)
    cs_f = np.concatenate([[0.0], np.cumsum(f)])
    cs_jf = np.concatenate([[0.0], np.cumsum(j * f)])
    a = np.arange(len(f) - n + 1)                     # window start, local index
    s_f = cs_f[a + n] - cs_f[a]
    s_xf = (cs_jf[a + n] - cs_jf[a]) - a * s_f        # x = 0 .. n-1 inside each window
    s_x = n * (n - 1) / 2.0
    s_xx = (n - 1) * n * (2 * n - 1) / 6.0
    slope = (n * s_xf - s_x * s_f) / (n * s_xx - s_x * s_x) / dt
    vz_max = np.lib.stride_tricks.sliding_window_view(
        np.abs(vz[i_contact:i_cap + 1].astype(float)), n).max(axis=1)
    ok = np.flatnonzero((np.abs(slope) < SETTLE_SLOPE_N_PER_S) & (vz_max < SETTLE_VZ_M_PER_S))
    return None if ok.size == 0 else int(i_contact + ok[0] + n - 1)


def sign_flips(t, f, block_s):
    """Sign changes of df/dt on block means of f, zero differences skipped."""
    dt = float(np.median(np.diff(t)))
    n = max(1, int(round(block_s / dt)))
    blocks = len(f) // n
    means = f[:blocks * n].reshape(blocks, n).mean(axis=1)
    s = np.sign(np.diff(means))
    s = s[s != 0]
    return int(np.sum(s[1:] != s[:-1]))


def near(name, value, threshold):
    """A note if value is within NEAR_FRAC of threshold, with its side and margin; else None."""
    gap = value - threshold
    if abs(gap) > NEAR_FRAC * threshold:
        return None
    side = 'above' if gap > 0 else 'below' if gap < 0 else 'exactly at'
    return (f'{name} {value:.4g} is {side} the {threshold:g} threshold by {abs(gap):.3g} '
            f'({100.0 * abs(gap) / threshold:.1f} %)')


def classify(m, f_des):
    """Verdict and near-threshold notes from the window metrics m."""
    notes = [near('peak |f_n|', m['peak_abs_f_n'], UNSTABLE_PEAK_N),
             near('window std', m['std'], UNSTABLE_STD_N),
             near('df/dt sign flips', m['flips'], UNSTABLE_FLIPS),
             near('|mean - f_des|', abs(m['mean'] - f_des), CONVERGED_TOL_N),
             near('window std', m['std'], CONVERGED_STD_N),
             near('|slope|', abs(m['slope']), DRIFT_SLOPE_N_PER_S)]
    notes = [n for n in notes if n]

    if (m['aborted'] or m['overloaded'] or m['any_nan'] or m['peak_abs_f_n'] > UNSTABLE_PEAK_N
            or m['std'] > UNSTABLE_STD_N or m['flips'] > UNSTABLE_FLIPS):
        return 'UNSTABLE', notes
    if abs(m['mean'] - f_des) <= CONVERGED_TOL_N and m['std'] <= CONVERGED_STD_N:
        return 'CONVERGED', notes
    if abs(m['slope']) > DRIFT_SLOPE_N_PER_S and np.sign(m['slope']) == np.sign(f_des - m['mean']):
        return 'DID NOT CONVERGE', notes
    return 'STUCK', notes


def window_metrics(t, f_n, pen_m, w):
    """f_n statistics over the samples selected by mask w."""
    tw, fw, pw = t[w], f_n[w], pen_m[w]
    pen = pw > 0.0
    return {'mean': float(fw.mean()), 'std': float(fw.std()),
            'min': float(fw.min()), 'max': float(fw.max()),
            'slope': float(np.polyfit(tw, fw, 1)[0]),
            'flips': sign_flips(tw, fw, FLIP_BLOCK_S),
            'achieved_stiffness_n_per_mm': (float(fw[pen].mean() / (pw[pen].mean() * 1000.0))
                                            if pen.any() else None)}


def run_cell(cell_dir, k, k_contact, kp_gain, hold_after_s, dt):
    # The hold runs to the cap plus one verdict window, so a window starting at the cap fits.
    settle = SETTLE_CAP_S + VERDICT_WINDOW_S
    max_cycles = int(math.ceil(
        (NO_CONTACT_S + settle + hold_after_s + AFTER_UNLOAD_S + RUN_MARGIN_S) / dt))
    runner = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run_surface.py')
    cmd = [sys.executable, runner, '--out-dir', cell_dir,
           '--contact-solref-k', repr(k), '--kp', repr(kp_gain), '--ki', repr(KI),
           '--wipe-periods', '0', '--settle-s', repr(settle), '--max-cycles', str(max_cycles)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    os.makedirs(cell_dir, exist_ok=True)
    with open(os.path.join(cell_dir, 'stdout.txt'), 'w') as f:
        f.write(proc.stdout + proc.stderr)

    cell = {'solref_k': k, 'kp': kp_gain, 'ki': KI, 'dir': os.path.basename(cell_dir),
            'settle_s': settle, 'max_cycles': max_cycles,
            'calibration_stiffness_n_per_mm': k_contact / 1000.0}
    summary_path = os.path.join(cell_dir, 'summary.json')
    if not os.path.exists(summary_path):
        cell.update(verdict='NO RESULT', notes=[f'run exited {proc.returncode} with no summary.json'])
        return cell
    with open(summary_path) as f:
        s = json.load(f)
    log = np.genfromtxt(os.path.join(cell_dir, s['csv']), delimiter=',', names=True)
    t, f_n = log['t_s'], log['f_n']

    n_con = log['n_contacts'].astype(int)
    changes = np.flatnonzero(np.diff(n_con)) + 1
    cell.update(
        summary=s,
        n_contacts_min=int(n_con.min()), n_contacts_max=int(n_con.max()),
        n_contacts_changes=[{'t_s': float(t[i]), 'from': int(n_con[i - 1]), 'to': int(n_con[i])}
                            for i in changes])

    t_c, t_u = s['t_contact_s'], s['t_unload_s']
    if t_c is None or t_u is None or t[-1] < t_u:
        aborted = s['aborted'] or s['overloaded']
        cell.update(verdict='UNSTABLE' if aborted else 'NO RESULT',
                    notes=[f"no verdict window: ended by {s['end_reason']}"])
        return cell

    f_des = s['profile']['f_des_n']
    pen_m = log['penetration_m']
    after = (t >= t_c) & (t < t_u)
    within = np.flatnonzero(after & (np.abs(f_n - f_des) <= WITHIN_TOL_N))
    cell.update(t_within_0p1_s=None if within.size == 0 else float(t[within[0]] - t_c),
                peak_f_n_after_contact=float(np.nanmax(f_n[after])))

    # 1. Run-level instability needs no window.
    run = {'aborted': s['aborted'], 'overloaded': s['overloaded'],
           'any_nan': bool(np.any(np.isnan(f_n))), 'peak_abs_f_n': s['peak_abs_f_n']}
    if (run['aborted'] or run['overloaded'] or run['any_nan']
            or run['peak_abs_f_n'] > UNSTABLE_PEAK_N):
        cell.update(verdict='UNSTABLE', notes=['run-level: abort, overload, NaN or peak |f_n|'],
                    run=run, settle_time_s=None)
        return cell

    n = int(round(SETTLE_WINDOW_S / dt))
    i_contact = int(np.searchsorted(t, t_c))
    i_cap = int(np.searchsorted(t, t_c + SETTLE_CAP_S, side='right')) - 1
    i_s = settle_index(f_n, log['vz'], i_contact, i_cap, n, dt)

    # 2. Not settled: only the instability rules are applied, to the last window before the cap.
    if i_s is None:
        w = (t > t_c + SETTLE_CAP_S - VERDICT_WINDOW_S) & (t <= t_c + SETTLE_CAP_S)
        m = dict(run, **window_metrics(t, f_n, pen_m, w))
        unstable = m['std'] > UNSTABLE_STD_N or m['flips'] > UNSTABLE_FLIPS
        cell.update(verdict='UNSTABLE' if unstable else 'NOT SETTLED', settle_time_s=None,
                    notes=[f'no settle within {SETTLE_CAP_S:g} s of first contact; metrics are '
                           f'the last {VERDICT_WINDOW_S:g} s before the cap'],
                    window=m)
        return cell

    # 3. Settled: the full classification on [t_s, t_s + VERDICT_WINDOW_S].
    t_s = float(t[i_s])
    w = (t >= t_s) & (t <= t_s + VERDICT_WINDOW_S)
    m = dict(run, **window_metrics(t, f_n, pen_m, w))
    rise = (t >= t_c) & (t <= t_s + VERDICT_WINDOW_S)
    f_inf, amp, tau_fit = fit_exp_rise(t[rise], f_n[rise], t_c)
    verdict, notes = classify(m, f_des)
    cell.update(verdict=verdict, notes=notes, window=m, settle_time_s=t_s - t_c,
                fit={'f_inf': f_inf, 'A': amp, 'tau_s': tau_fit})
    return cell


def print_cell(c):
    print(f"\n── {c['dir']}  solref k {c['solref_k']:g}, kp {c['kp']:g}, ki {c['ki']:g} "
          f"──  {c['verdict']}")
    st = c.get('settle_time_s')
    print(f"  hold {c['settle_s']:g} s after contact (max_cycles {c['max_cycles']}); settle time "
          f"{'not settled' if st is None else f'{st:.3f} s'}")
    for n in c.get('notes', []):
        print(f'  NEAR/NOTE: {n}')
    if 'summary' not in c:
        return
    s = c['summary']
    if 'peak_f_n_after_contact' in c:
        tw = c['t_within_0p1_s']
        print(f"  first within {WITHIN_TOL_N:g} N of f_des: "
              f"{'not reached' if tw is None else f'{tw:.3f} s after contact'}; peak f_n after "
              f"contact {c['peak_f_n_after_contact']:.4f} N")
    if 'window' in c:
        m = c['window']
        stiff = m['achieved_stiffness_n_per_mm']
        print(f"  window {VERDICT_WINDOW_S:g} s: f_n mean {m['mean']:.4f} / std {m['std']:.4f} / "
              f"min {m['min']:.4f} / max {m['max']:.4f} N, slope {m['slope']:+.4f} N/s, "
              f"flips {m['flips']}")
        print(f"  achieved stiffness {'n/a' if stiff is None else f'{stiff:.3f} N/mm'} "
              f"(calibration {c['calibration_stiffness_n_per_mm']:.3f})")
        fit = c.get('fit')
        if fit:
            print(f"  fitted tau {fit['tau_s']:.4f} s (f_inf {fit['f_inf']:.4f} N, "
                  f"A {fit['A']:.4f} N)")
    print(f"  contact t {s['t_contact_s']}, unloadStart t {s['t_unload_s']}, peak |f_n| "
          f"{s['peak_abs_f_n']:.4f} N, aborted {s['abort_reason'] or 'no'}, "
          f"overload {'yes' if s['overloaded'] else 'no'}")
    print(f"  interventions: " + ', '.join(f'{k} {v}' for k, v in s['interventions'].items()))
    ch = c['n_contacts_changes']
    print(f"  n_contacts min {c['n_contacts_min']} max {c['n_contacts_max']}, {len(ch)} changes"
          + (':' if ch else ''))
    for e in ch[:CHANGES_PRINTED]:
        print(f"    t {e['t_s']:.3f} s: {e['from']} -> {e['to']}")
    if len(ch) > CHANGES_PRINTED:
        print(f'    ... {len(ch) - CHANGES_PRINTED} more in sweep_results.json')


def print_table(title, cells, fmt, kp_grid):
    print(f'\n{title}')
    print(f"{'solref k':>9} | " + ' | '.join(f'kp {kp_gain:<14g}' for kp_gain in kp_grid))
    for k, _ in SOLREF_GRID:
        row = [fmt(cells[(k, kp_gain)]) for kp_gain in kp_grid]
        print(f'{k:>9g} | ' + ' | '.join(f'{v:<17}' for v in row))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out-dir', default=None,
                        help=f'sweep folder (default {DEFAULT_RUNS_DIR}/<timestamp>_sim_sweep)')
    parser.add_argument('--kp', type=float, nargs='+', default=KP_GRID,
                        help='reflex kp values [m/s per N] (default: %(default)s)')
    args = parser.parse_args()
    kp_grid = args.kp
    out_dir = args.out_dir or os.path.join(
        DEFAULT_RUNS_DIR, datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S') + '_sim_sweep')
    os.makedirs(out_dir, exist_ok=True)
    hold_after_s = kp.SurfaceTaskProfile().hold_after_s

    cells = {}
    for k, k_contact in SOLREF_GRID:
        for kp_gain in kp_grid:
            cell_dir = os.path.join(out_dir, f'k_{k:g}_kp_{kp_gain:g}')
            cells[(k, kp_gain)] = run_cell(cell_dir, k, k_contact, kp_gain, hold_after_s, kp.kDtS)
            print(f"ran {os.path.basename(cell_dir)}: {cells[(k, kp_gain)]['verdict']}", flush=True)

    for key in sorted(cells):
        print_cell(cells[key])

    print_table('VERDICTS (solref k down, reflex kp across)', cells, lambda c: c['verdict'],
                kp_grid)

    def stiffness(c):
        v = c.get('window', {}).get('achieved_stiffness_n_per_mm')
        return 'n/a' if v is None else f'{v:.3f} N/mm'
    print_table('ACHIEVED STIFFNESS over the verdict window', cells, stiffness, kp_grid)

    def settle_time(c):
        v = c.get('settle_time_s')
        return 'not settled' if v is None else f'{v:.3f} s'
    print_table('SETTLE TIME after first contact', cells, settle_time, kp_grid)

    print(f'\nAchieved stiffness more than {100 * STIFFNESS_SHIFT_FRAC:g} % off the calibration:')
    shifted = 0
    for key in sorted(cells):
        c = cells[key]
        v = c.get('window', {}).get('achieved_stiffness_n_per_mm')
        ref = c['calibration_stiffness_n_per_mm']
        if v is not None and abs(v - ref) > STIFFNESS_SHIFT_FRAC * ref:
            shifted += 1
            print(f"  {c['dir']}: {v:.3f} vs {ref:.3f} N/mm ({100.0 * (v - ref) / ref:+.1f} %)")
    if not shifted:
        print('  none')

    with open(os.path.join(out_dir, 'sweep_results.json'), 'w') as f:
        json.dump([cells[key] for key in sorted(cells)], f, indent=2)
        f.write('\n')
    print(f'\nSweep folder: {out_dir}')


if __name__ == '__main__':
    main()
