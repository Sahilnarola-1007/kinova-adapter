"""Robustness sweep: does the adapter hold the commanded force across contact stiffness and reflex gain?

Runs run_surface.py once per (solref stiffness, reflex kp) cell, ki = 0, no wipe window, and
classifies each cell from the last VERDICT_WINDOW_S before unloadStart:

  UNSTABLE          abort, overload latch, any NaN, peak |f_n| over the WHOLE run above
                    UNSTABLE_PEAK_N, window std above UNSTABLE_STD_N, or more than
                    UNSTABLE_FLIPS sign changes of df/dt in the window
  CONVERGED         |mean - f_des| <= CONVERGED_TOL_N and std <= CONVERGED_STD_N
  DID NOT CONVERGE  neither of the above, and |slope| > DRIFT_SLOPE_N_PER_S pointing toward f_des
  STUCK             everything else: flat, at the wrong value

The rules are applied in that order. A quantity within NEAR_FRAC of a threshold is reported
with its side and margin, since a verdict that close is not robust to the threshold choice.

df/dt sign changes are counted on FLIP_BLOCK_S block means of the logged f_n, with zero
differences skipped: f_n is logged to 1e-6 N, so a flat hold is mostly exact zeros, and the
block means keep sample-level numerical noise from reading as chatter.

unloadStart comes from the source's schedule (first contact + settle_s + hold_after_s, as
written by run_surface.py), not from the logged f_des, which changes up to one policy period
later.

The hold window is sized from a predicted time constant of the reflex loop,
tau = 1 / (kp * k_eff) with 1/k_eff = 1/k_contact + 1/K_ARM_N_PER_M, and settle_s =
clamp(SETTLE_PER_TAU * tau, SETTLE_MIN_S, SETTLE_MAX_S). The prediction only sizes the window;
nothing is judged against it.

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
# 5 N hold, as measured by calibrate_contact.py [N/m]; that value sizes the window and is
# the reference for the stiffness-shift check.
SOLREF_GRID = [(0.5, 395.0), (2.0, 1288.0), (7.5, 3935.0), (20.0, 7732.0)]
KP_GRID = [0.0001, 0.0003, 0.001, 0.003]     # [m/s per N]
KI = 0.0                                     # [m/s per N.s], passed explicitly to every cell

# Arm stiffness along the press direction [N/m]. An estimate derived from the settled press,
# not measured at the hold; it only sizes the window.
K_ARM_N_PER_M = 7170.0
SETTLE_PER_TAU = 8.0
SETTLE_MIN_S = 20.0
SETTLE_MAX_S = 120.0
RUN_MARGIN_S = 5.0          # [s] on top of the longest a cell can need, for --max-cycles

VERDICT_WINDOW_S = 2.0      # [s] before unloadStart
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


def predicted_tau(kp_gain, k_contact):
    k_eff = 1.0 / (1.0 / k_contact + 1.0 / K_ARM_N_PER_M)
    return 1.0 / (kp_gain * k_eff)


def settle_for(tau):
    return min(max(SETTLE_PER_TAU * tau, SETTLE_MIN_S), SETTLE_MAX_S)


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


def run_cell(cell_dir, k, k_contact, kp_gain, hold_after_s, dt):
    tau = predicted_tau(kp_gain, k_contact)
    settle = settle_for(tau)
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
            'predicted_tau_s': tau, 'settle_s': settle, 'max_cycles': max_cycles,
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

    w = (t >= t_u - VERDICT_WINDOW_S) & (t < t_u)
    tw, fw, pw = t[w], f_n[w], log['penetration_m'][w]
    pen = pw > 0.0
    m = {'aborted': s['aborted'], 'overloaded': s['overloaded'],
         'any_nan': bool(np.any(np.isnan(f_n))), 'peak_abs_f_n': s['peak_abs_f_n'],
         'mean': float(fw.mean()), 'std': float(fw.std()),
         'min': float(fw.min()), 'max': float(fw.max()),
         'slope': float(np.polyfit(tw, fw, 1)[0]),
         'flips': sign_flips(tw, fw, FLIP_BLOCK_S),
         'achieved_stiffness_n_per_mm': (float(fw[pen].mean() / (pw[pen].mean() * 1000.0))
                                         if pen.any() else None)}
    rise = (t >= t_c) & (t < t_u)
    f_inf, amp, tau_fit = fit_exp_rise(t[rise], f_n[rise], t_c)
    verdict, notes = classify(m, s['profile']['f_des_n'])
    cell.update(verdict=verdict, notes=notes, window=m,
                fit={'f_inf': f_inf, 'A': amp, 'tau_s': tau_fit})
    return cell


def print_cell(c):
    print(f"\n── {c['dir']}  solref k {c['solref_k']:g}, kp {c['kp']:g}, ki {c['ki']:g} "
          f"──  {c['verdict']}")
    print(f"  predicted tau {c['predicted_tau_s']:.3f} s -> settle_s {c['settle_s']:.1f} s "
          f"(max_cycles {c['max_cycles']})")
    for n in c.get('notes', []):
        print(f'  NEAR/NOTE: {n}')
    if 'summary' not in c:
        return
    s = c['summary']
    if 'window' in c:
        m = c['window']
        stiff = m['achieved_stiffness_n_per_mm']
        print(f"  window {VERDICT_WINDOW_S:g} s: f_n mean {m['mean']:.4f} / std {m['std']:.4f} / "
              f"min {m['min']:.4f} / max {m['max']:.4f} N, slope {m['slope']:+.4f} N/s, "
              f"flips {m['flips']}")
        print(f"  achieved stiffness {'n/a' if stiff is None else f'{stiff:.3f} N/mm'} "
              f"(calibration {c['calibration_stiffness_n_per_mm']:.3f})")
        fit = c['fit']
        print(f"  fitted tau {fit['tau_s']:.4f} s (f_inf {fit['f_inf']:.4f} N, A {fit['A']:.4f} N)")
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
