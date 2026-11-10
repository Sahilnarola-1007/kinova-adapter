"""Plots and summarises one run_surface.py log: python3 plot_run.py <path-to-log.csv>.

Writes three PNGs beside the CSV and prints each path. Every column is resolved by name;
a panel whose column is missing is skipped with a warning, never guessed by index.

unloadStart is not a column. It is read off the log as the first row after contact where
f_des drops to 0, so it carries the policy-period quantisation of the action holder.

Units: seconds, newtons, metres per second, radians per second; max_gap_deg in degrees.
"""

import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

FORCE_REFS_N = [(5.0, 'f_des 5 N'), (15.0, 'f_n_max 15 N'), (20.0, 'overload 20 N')]
REFLEX_CLAMP = 0.02       # [m/s] |vz| bound of the admittance reflex
GAP_ABORT_DEG = 1.5       # [deg] kGapAbortDeg
ZOOM_S = 2.0              # [s] after contact, Figure 2
SUMMARY_WINDOW_S = 1.0    # [s] before unloadStart

# Search range for the fitted time constant [s].
TAU_MIN_S = 1e-3
TAU_MAX_S = 1e3


def warn(msg):
    print(f'WARNING: {msg}')


class Log:
    """The CSV as named columns."""

    def __init__(self, path):
        self.data = np.genfromtxt(path, delimiter=',', names=True)
        self.names = set(self.data.dtype.names)

    def has(self, *names, panel=None):
        missing = [n for n in names if n not in self.names]
        if missing and panel:
            warn(f'skipping {panel}: missing column(s) {", ".join(missing)}')
        return not missing

    def __getitem__(self, name):
        return self.data[name]


def fit_exp_rise(t, f, t0):
    """Least squares fit of f(t) = f_inf - A*exp(-(t - t0)/tau); returns (f_inf, A, tau).

    For a fixed tau the model is linear in f_inf and A, so those come from a linear solve
    and only tau is searched: a log-spaced scan, then a golden-section refinement.
    """
    x = t - t0

    def solve(tau):
        basis = np.column_stack([np.ones_like(x), -np.exp(-x / tau)])
        coef, *_ = np.linalg.lstsq(basis, f, rcond=None)
        resid = f - basis @ coef
        return float(resid @ resid), coef

    taus = np.logspace(math.log10(TAU_MIN_S), math.log10(TAU_MAX_S), 200)
    costs = [solve(tau)[0] for tau in taus]
    i = int(np.argmin(costs))
    lo, hi = math.log(taus[max(i - 1, 0)]), math.log(taus[min(i + 1, len(taus) - 1)])

    g = (math.sqrt(5.0) - 1.0) / 2.0
    a, b = hi - g * (hi - lo), lo + g * (hi - lo)
    for _ in range(100):
        if solve(math.exp(a))[0] < solve(math.exp(b))[0]:
            hi = b
        else:
            lo = a
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
    tau = math.exp(0.5 * (lo + hi))
    _, (f_inf, amp) = solve(tau)
    return float(f_inf), float(amp), tau


def mark_contact(ax, t_contact):
    if t_contact is not None:
        ax.axvline(t_contact, color='k', linestyle='--', linewidth=0.8)


def write(fig, path):
    fig.savefig(path, dpi=120)
    plt.close(fig)
    print(f'Wrote {path}')


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: python3 plot_run.py <path-to-log.csv>')
    csv_path = os.path.abspath(sys.argv[1])
    out_dir = os.path.dirname(csv_path)
    title = os.path.basename(out_dir)
    log = Log(csv_path)

    if not log.has('t_s'):
        sys.exit("ERROR: no 't_s' column; every figure is plotted against it")
    t = log['t_s']

    # Contact instant and unloadStart, each only if its columns exist.
    t_contact = i_contact = None
    if log.has('in_contact', panel='contact marker'):
        hits = np.flatnonzero(log['in_contact'] == 1)
        if hits.size:
            i_contact = int(hits[0])
            t_contact = float(t[i_contact])
    t_unload = None
    if i_contact is not None and log.has('f_des', panel='unloadStart detection'):
        drops = np.flatnonzero(log['f_des'][i_contact:] == 0.0)
        if drops.size:
            t_unload = float(t[i_contact + drops[0]])

    # ── Figure 1: the whole run ─────────────────────────────────────────────
    fig, axes = plt.subplots(7, 1, sharex=True, figsize=(12, 18))
    fig.suptitle(title)

    ax = axes[0]
    if log.has('f_n', 'f_des', panel='panel 1 (f_n, f_des)'):
        ax.plot(t, log['f_n'], label='f_n')
        ax.plot(t, log['f_des'], label='f_des')
        if log.has('in_contact'):
            ax.fill_between(t, 0, 1, where=log['in_contact'] == 1, color='tab:green',
                            alpha=0.1, transform=ax.get_xaxis_transform(), label='in contact')
        for y, label in FORCE_REFS_N:
            ax.axhline(y, color='grey', linestyle=':', linewidth=0.8)
            ax.annotate(label, (1.0, y), xycoords=('axes fraction', 'data'),
                        ha='right', va='bottom', fontsize=8, color='grey')
        ax.legend(loc='upper left')
    ax.set_ylabel('force [N]')

    ax = axes[1]
    if log.has('vz', panel='panel 2 (vz)'):
        ax.plot(t, log['vz'])
        for y in (REFLEX_CLAMP, -REFLEX_CLAMP):
            ax.axhline(y, color='grey', linestyle=':', linewidth=0.8)
    ax.set_ylabel('vz [m/s]')

    ax = axes[2]
    if log.has('f_meas_x', 'f_meas_y', 'f_meas_z', panel='panel 3 (f_meas)'):
        for c in ('f_meas_x', 'f_meas_y', 'f_meas_z'):
            ax.plot(t, log[c], label=c)
        ax.legend(loc='upper left')
    ax.set_ylabel('f_meas, TOOL [N]')

    ax = axes[3]
    if log.has('w_manip', panel='panel 4 (w_manip)'):
        ax.plot(t, log['w_manip'])
        ax.set_yscale('log')
    ax.set_ylabel('w_manip [-]')

    ax = axes[4]
    if log.has('max_gap_deg', panel='panel 5 (max_gap_deg)'):
        ax.plot(t, log['max_gap_deg'])
        ax.axhline(GAP_ABORT_DEG, color='tab:red', linestyle=':', linewidth=0.8,
                   label=f'kGapAbortDeg {GAP_ABORT_DEG}')
        ax.legend(loc='upper left')
    ax.set_ylabel('max gap [deg]')

    ax = axes[5]
    if log.has('hold_run', 'ik_ok', panel='panel 6 (hold_run, ik_ok)'):
        ax.plot(t, log['hold_run'], label='hold_run [cycles]')
        ax.plot(t, log['ik_ok'], label='ik_ok [0/1]')
        ax.legend(loc='upper left')
    ax.set_ylabel('cycles / flag')

    ax = axes[6]
    if log.has('qvel_norm', panel='panel 7 (qvel_norm)'):
        ax.plot(t, log['qvel_norm'])
    ax.set_ylabel('||qvel|| [rad/s]')
    ax.set_xlabel('t [s]')

    for ax in axes:
        mark_contact(ax, t_contact)
    fig.tight_layout()
    write(fig, os.path.join(out_dir, 'run_overview.png'))

    # ── Figure 2: first seconds after contact ───────────────────────────────
    if t_contact is None:
        warn('skipping figure 2: no contact in the log')
    elif log.has('f_n', panel='figure 2'):
        m = (t >= t_contact) & (t <= t_contact + ZOOM_S)
        fig, ax = plt.subplots(figsize=(10, 5))
        ax.plot(t[m], log['f_n'][m], label='f_n')
        mark_contact(ax, t_contact)
        ax.set_xlabel('t [s]')
        ax.set_ylabel('f_n [N]')
        ax.set_title(f'{title}: first {ZOOM_S:g} s after contact')
        ax.legend()
        fig.tight_layout()
        write(fig, os.path.join(out_dir, 'contact_zoom.png'))

    # ── Figure 3: rise to the held force, with the exponential fit ──────────
    fit = None
    if t_contact is None or t_unload is None:
        warn('skipping figure 3: contact or unloadStart not found in the log')
    elif log.has('f_n', panel='figure 3'):
        m = (t >= t_contact) & (t < t_unload)
        tw, fw = t[m], log['f_n'][m]
        fit = fit_exp_rise(tw, fw, t_contact)
        f_inf, amp, tau = fit
        fig, ax = plt.subplots(figsize=(10, 5))
        ax.plot(tw, fw, label='f_n')
        ax.plot(tw, f_inf - amp * np.exp(-(tw - t_contact) / tau), '--',
                label=f'fit: f_inf {f_inf:.4f} N, A {amp:.4f} N, tau {tau:.4f} s')
        mark_contact(ax, t_contact)
        ax.set_xlabel('t [s]')
        ax.set_ylabel('f_n [N]')
        ax.set_title(f'{title}: contact to unloadStart')
        ax.legend()
        fig.tight_layout()
        write(fig, os.path.join(out_dir, 'hold_fit.png'))

    # ── Summary ─────────────────────────────────────────────────────────────
    print('\n========== RUN SUMMARY ==========')
    print(f'  Rows:                         {len(t)}')
    if t_contact is None:
        print('  First contact:                none')
    else:
        print(f'  First contact:                t = {t_contact:.3f} s (row {i_contact})')
        if log.has('f_n'):
            print(f'  f_n at contact:               {log["f_n"][i_contact]:.4f} N')
    if t_unload is not None:
        print(f'  unloadStart (f_des -> 0):     t = {t_unload:.3f} s')
        if log.has('f_n'):
            m = (t >= t_unload - SUMMARY_WINDOW_S) & (t < t_unload)
            w = log['f_n'][m]
            print(f'  f_n last {SUMMARY_WINDOW_S:g} s before unload:  '
                  f'min {w.min():.4f} / mean {w.mean():.4f} / max {w.max():.4f} N')
    if log.has('f_n'):
        print(f'  Peak |f_n|:                   {np.nanmax(np.abs(log["f_n"])):.4f} N')
    if fit is not None:
        print(f'  Fitted tau:                   {fit[2]:.4f} s  '
              f'(f_inf {fit[0]:.4f} N, A {fit[1]:.4f} N)')
    if log.has('ik_ok'):
        print(f'  Rows with ik_ok false:        {int(np.sum(log["ik_ok"] == 0))}')
    if log.has('pos_refused_mask'):
        print(f'  Rows with pos_refused_mask:   {int(np.sum(log["pos_refused_mask"] != 0))}')
    if log.has('max_gap_deg'):
        print(f'  Peak max_gap_deg:             {np.nanmax(log["max_gap_deg"]):.4f} deg')
    print('=================================')


if __name__ == '__main__':
    main()
