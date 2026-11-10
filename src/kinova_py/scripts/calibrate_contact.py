"""Achieved contact stiffness over a range of bar_block solref values, at the 5 N hold.

Runs run_surface.py once per solref stiffness, with no wipe window and a long settle so the
hold is settled before unloadStart, and tabulates the achieved stiffness each run reports.
This is a measurement for choosing a sweep grid. Nothing inverts it: a sweep sets solref and
reads back what it achieved.

Usage: python3 calibrate_contact.py --out-dir DIR [--k K [K ...]] [--settle-s S]
"""

import argparse
import json
import os
import subprocess
import sys

# Solref stiffness values to measure, direct form. Spans the scene value by an order of
# magnitude below and ~2x above.
DEFAULT_K = [0.5, 1.0, 2.0, 3.0, 5.0, 7.5, 11.5, 15.0, 20.0]
DEFAULT_SETTLE_S = 20.0   # [s] first contact -> unload, with no wipe window


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out-dir', required=True, help='one sub-directory per run is written here')
    parser.add_argument('--k', type=float, nargs='+', default=DEFAULT_K,
                        help='solref stiffness values, direct form')
    parser.add_argument('--settle-s', type=float, default=DEFAULT_SETTLE_S,
                        help='SurfaceTaskProfile.settle_s [s] for every run')
    args = parser.parse_args()

    runner = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run_surface.py')
    table = []
    for k in args.k:
        run_dir = os.path.join(args.out_dir, f'k_{k:g}')
        cmd = [sys.executable, runner, '--out-dir', run_dir, '--contact-solref-k', f'{k!r}',
               '--wipe-periods', '0', '--settle-s', f'{args.settle_s!r}']
        proc = subprocess.run(cmd, capture_output=True, text=True)
        os.makedirs(run_dir, exist_ok=True)
        with open(os.path.join(run_dir, 'stdout.txt'), 'w') as f:
            f.write(proc.stdout + proc.stderr)
        window = None
        summary_path = os.path.join(run_dir, 'summary.json')
        if proc.returncode == 0 and os.path.exists(summary_path):
            with open(summary_path) as f:
                window = json.load(f)['settled_window']
        if not window or window['achieved_stiffness_n_per_mm'] is None:
            table.append((k, None, f'exit {proc.returncode}, see {run_dir}/stdout.txt'))
        else:
            table.append((k, (window['achieved_stiffness_n_per_mm'], window['f_n_mean'],
                              window['penetration_mean_m'] * 1000.0), ''))
        print(f'k {k:g}: done', flush=True)

    print(f'\nsettle_s {args.settle_s:g} s, no wipe; window = last 1 s before unloadStart')
    print(f'{"solref k":>9} {"achieved N/mm":>14} {"f_n N":>8} {"pen mm":>8}')
    for k, row, note in table:
        if row is None:
            print(f'{k:>9g} {"-":>14} {"-":>8} {"-":>8}  {note}')
        else:
            print(f'{k:>9g} {row[0]:>14.3f} {row[1]:>8.4f} {row[2]:>8.4f}')


if __name__ == '__main__':
    main()
