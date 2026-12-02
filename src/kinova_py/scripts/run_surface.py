"""Simulated surface run: approach, press to 5 N, hold, unload. Logs one CSV row per cycle.

The chain is the compiled C++ ControlCycle, driven exactly as the hardware loop drives it:
the same task frame, action source, policy-rate holder, tangential gate, overload latch and
HOLD rule, with the same shared constants. Only the transport differs: SimArm stands in for
Kortex, so there are no degrees on the way in or out, no clock and no sleeping.

Per cycle: feedback from the previous command -> wrap -> gravity compensation -> action ->
step() -> next command. The command computed in cycle k reaches the servos in cycle k+1, as it does on the
arm, where it goes out on the next Refresh.

Units: radians, metres, newtons, seconds. Joint columns are radians; max_gap_deg is degrees,
the unit its abort threshold is stated in.

Every knob defaults to the model and the C++ as built, and a knob left out is not written at
all, so a bare run is the reference run.

The contact columns are taken before the cycle's step, so they are the same instant as the
force reading the cycle acts on. The achieved contact stiffness in the summary is f_n divided
by penetration_m, averaged over the last second before unloadStart, where the hold has settled
(the ratio is noise early in the rise). With more than one contact point it is an EFFECTIVE
stiffness of the whole contact patch, not a per-contact one.

Besides log.csv the run writes summary.json: the settings used and the summary figures, so
a driver reads results rather than parsing the printout. Quantities a run does not reach
(no contact, no unload) are null.
"""

import argparse
import datetime
import json
import math
import os
import sys

import numpy as np

import kinova_py as kp
from kinova_py.sim_arm import NUM_JOINTS, SimArm

# The 19 Oct tool-down pose, signed degrees: the hardware hold pose, and the pose the
# scene's block position is derived from.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]

# Taught horizontal surface below the tool. Columns are task x, y, z in base axes:
# task x = base +x (the wipe direction), task z = base -z (into the surface),
# task y = z cross x = base -y. Rx(180 deg), a proper rotation.
R_BASE_TASK = np.array([[1.0,  0.0,  0.0],
                        [0.0, -1.0,  0.0],
                        [0.0,  0.0, -1.0]])

# Run-level backstops. The force one must sit above kForceOverloadN, so the overload latch
# unloads first and this abort catches only a force the unload failed to stop.
ABORT_F_N = 50.0          # [N]
ABORT_QVEL = 5.0          # [rad/s], ||qvel||_2 over the arm's joints
MAX_CYCLES = 60000
NO_CONTACT_S = 15.0       # [s] no contact by then ends the run as a result, not a fault
AFTER_UNLOAD_S = 2.0      # [s] run on past unloadStart() to see contact released
SUMMARY_WINDOW_S = 1.0    # [s] f_n statistics over the last part of the run

DEFAULT_RUNS_DIR = os.path.expanduser('~/kinova_learning/runs')


def wrap_pi(a):
    """Angle [rad] to (-pi, pi]; the radian form of step1_loop's toSignedDeg."""
    w = math.fmod(a, 2.0 * math.pi)
    if w < 0.0:
        w += 2.0 * math.pi
    return w - 2.0 * math.pi if w > math.pi else w


def wrap_diff_deg(d):
    """Separation [deg] on the circle, in (-180, 180]; step1_loop's wrapDiffDeg."""
    d = math.fmod(d + 180.0, 360.0)
    if d <= 0.0:
        d += 360.0
    return d - 180.0


def default_scene_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('kinova_sim'),
                        'models', 'gen3', 'insertion_scene.xml')


def check_rotation(R):
    """Abort unless R is a proper rotation: a reflection would invert the press direction."""
    det = np.linalg.det(R)
    orth = np.max(np.abs(R.T @ R - np.eye(3)))
    if not (abs(det - 1.0) < 1e-12 and orth < 1e-12):
        sys.exit(f'ABORT: task frame is not a rotation (det {det:.6g}, max |R^T R - I| {orth:.3g})')


def bar_block_contacts(arm):
    """Number of active contacts between the tool bar and the block."""
    return arm.contact_summary()[0]


def finite_or_none(x):
    """JSON has no NaN; a quantity that does not exist in this run is null."""
    return float(x) if x is not None and math.isfinite(x) else None


def settled_window(t_unload, dt, f_n_history, pen_history):
    """f_n statistics and achieved stiffness over the settled window, plus a summary string.

    The window is the SUMMARY_WINDOW_S before unloadStart. Stiffness is mean f_n / mean
    penetration [N/mm]; rows with no penetration are left out rather than divided by, since
    a ratio needs an overlap.
    """
    if not math.isfinite(t_unload):
        return None, 'n/a (no contact, so no settled hold)'
    k1 = min(int(round(t_unload / dt)), len(f_n_history))
    k0 = max(0, int(round(t_unload / dt)) - int(round(SUMMARY_WINDOW_S / dt)))
    f_all = [f for f in f_n_history[k0:k1] if math.isfinite(f)]
    window = {'t_start_s': k0 * dt, 't_end_s': t_unload, 'rows': k1 - k0,
              'f_n_mean': None, 'f_n_std': None, 'f_n_min': None, 'f_n_max': None,
              'penetration_mean_m': None, 'stiffness_rows': 0, 'achieved_stiffness_n_per_mm': None}
    if f_all:
        window.update(f_n_mean=float(np.mean(f_all)), f_n_std=float(np.std(f_all)),
                      f_n_min=min(f_all), f_n_max=max(f_all))
    rows = [(f, p) for f, p in zip(f_n_history[k0:k1], pen_history[k0:k1])
            if p > 0.0 and math.isfinite(f)]
    if not rows:
        return window, f'n/a (no penetration in the {SUMMARY_WINDOW_S:g} s before unloadStart)'
    f_mean = sum(f for f, _ in rows) / len(rows)
    p_mean = sum(p for _, p in rows) / len(rows)
    stiffness = f_mean / (p_mean * 1000.0)
    window.update(penetration_mean_m=p_mean, stiffness_rows=len(rows),
                  achieved_stiffness_n_per_mm=stiffness)
    return window, (f'{stiffness:.3f} N/mm  (f_n {f_mean:.4f} N / penetration '
                    f'{p_mean * 1000.0:.4f} mm, {len(rows)} of {k1 - k0} rows before unloadStart)')


def any_nan(values):
    return any(math.isnan(v) for v in values)


def csv_header():
    cols = ['cycle', 'f_n', 'f_des', 'vz', 'in_contact', 'w_manip', 'pos_refused_mask']
    cols += [f'q_meas_rad{j}' for j in range(NUM_JOINTS)]
    cols += [f'q_send_rad{j}' for j in range(NUM_JOINTS)]
    cols += ['f_meas_x', 'f_meas_y', 'f_meas_z', 'max_gap_deg', 'hold_run']
    # Sim-only, appended so the shared columns keep step1_loop's names.
    cols += ['t_s', 'ik_ok', 'qvel_norm']
    cols += ['n_contacts', 'contact_normal_n', 'penetration_m']
    return ','.join(cols)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out-dir', default=None,
                        help=f'directory for log.csv (default {DEFAULT_RUNS_DIR}/<timestamp>_sim_hold)')
    parser.add_argument('--scene', default=None,
                        help="scene XML (default kinova_sim's installed insertion_scene.xml)")
    parser.add_argument('--kp', type=float, default=None,
                        help='reflex kp [m/s per N]; needs --ki (default: the C++ gains, not written)')
    parser.add_argument('--ki', type=float, default=None,
                        help='reflex ki [m/s per N.s]; needs --kp (default: the C++ gains, not written)')
    parser.add_argument('--contact-solref-k', type=float, default=None,
                        help="bar_block solref stiffness, direct form (written as solref[0] = -k); "
                             "damping is scaled by sqrt(k / k_scene) to keep the damping ratio "
                             "(default: the scene's value, not written)")
    parser.add_argument('--settle-s', type=float, default=None,
                        help='SurfaceTaskProfile.settle_s [s]: first contact -> wipe window '
                             '(default: the profile default)')
    parser.add_argument('--wipe-periods', type=int, default=None,
                        help='SurfaceTaskProfile.wipe_periods; 0 removes the wipe window, so the '
                             'hold lasts settle_s + hold_after_s (default: the profile default)')
    parser.add_argument('--max-cycles', type=int, default=MAX_CYCLES,
                        help=f'backstop on the run length, in cycles (default {MAX_CYCLES})')
    args = parser.parse_args()
    if (args.kp is None) != (args.ki is None):
        parser.error('--kp and --ki must be given together')
    if args.contact_solref_k is not None and not args.contact_solref_k > 0.0:
        parser.error('--contact-solref-k must be positive')
    if args.settle_s is not None and not args.settle_s >= 0.0:
        parser.error('--settle-s must be non-negative')
    if args.wipe_periods is not None and args.wipe_periods < 0:
        parser.error('--wipe-periods must be non-negative')
    if args.max_cycles < 1:
        parser.error('--max-cycles must be positive')

    out_dir = args.out_dir or os.path.join(
        DEFAULT_RUNS_DIR, datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S') + '_sim_hold')
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, 'log.csv')
    scene = args.scene or default_scene_path()
    dt = kp.kDtS

    # ── Setup ────────────────────────────────────────────────────────────────
    check_rotation(R_BASE_TASK)

    q_seed = [math.radians(d) for d in TOOL_DOWN_DEG]
    arm = SimArm(scene)
    solref_scene = arm.contact_solref()
    if args.contact_solref_k is not None:
        # Direct form: k and b are the reference spring's stiffness and damping per unit
        # mass, so its damping ratio is b / (2 sqrt(k)) and holding it means b ~ sqrt(k).
        k_scene, b_scene = solref_scene
        arm.set_contact_solref(args.contact_solref_k,
                               b_scene * math.sqrt(args.contact_solref_k / k_scene))
    arm.seed(q_seed)
    arm.settle()

    # Tare in free space, at the block's nominal position: the sagged tip still clears it.
    # The compensator takes its rotation from computeFK of the measured joints, the same
    # rotation step() projects the force with, never from MuJoCo's own body pose.
    if bar_block_contacts(arm) != 0:
        sys.exit('ABORT: the tool touches the block during the free-space tare')
    tool_mass, tool_cog, g = arm.tool_gravity_params()
    gravity = kp.GravityCompensator(tool_mass, tool_cog, g)
    q_raw, f_raw, t_raw = arm.read_wrench()
    bias = gravity.tareAt([np.concatenate([f_raw, t_raw])], [wrap_pi(q) for q in q_raw])
    if bias is None:
        sys.exit('ABORT: the gravity tare was refused (non-finite wrench or joint angle)')

    cycle = kp.ControlCycle(q_seed, kp.SafetyBounds(), kp.kDefaultLambda, kp.kDefaultToolOffsetZ)
    cycle.setTaskFrame(R_BASE_TASK)
    if args.kp is not None:
        cycle.setReflexGains(args.kp, args.ki)

    profile = kp.SurfaceTaskProfile()
    if args.settle_s is not None:
        profile.settle_s = args.settle_s
    if args.wipe_periods is not None:
        profile.wipe_periods = args.wipe_periods

    # The holder keeps the source alive, but the runner also reports contact to it.
    source = kp.SurfaceTaskSource(profile, False)
    holder = kp.ActionHolder(source, kp.kPolicyPeriodCycles, dt)

    solref = arm.contact_solref()
    gains = ('C++ defaults' if args.kp is None
             else f'kp {args.kp:g} m/s per N, ki {args.ki:g} m/s per N.s')
    print(f'Scene:      {scene}')
    print(f'Contact solref written: ({-solref[0]:g}, {-solref[1]:g})'
          f'{"  (scene value)" if args.contact_solref_k is None else ""}')
    print(f'Reflex gains: {gains}')
    print(f'Profile:    settle_s {profile.settle_s:g} s, wipe_periods {profile.wipe_periods}, '
          f'wipe_period_s {profile.wipe_period_s:g} s, hold_after_s {profile.hold_after_s:g} s')
    print(f'Task frame (columns = task x, y, z in base axes):\n{R_BASE_TASK}')
    print(f'Tool gravity: mass {tool_mass:g} kg, CoG [{tool_cog[0]:g} {tool_cog[1]:g} '
          f'{tool_cog[2]:g}] m from ft_site, g {g:g} m/s^2')
    print(f'Tare bias [N, TOOL frame]: force [{bias[0]: .5f} {bias[1]: .5f} {bias[2]: .5f}]'
          f'  torque [{bias[3]: .6f} {bias[4]: .6f} {bias[5]: .6f}] N.m')
    print(f'Log:        {csv_path}\n')

    # ── Loop ─────────────────────────────────────────────────────────────────
    q_send = list(q_seed)
    hold_run = hold_run_max = hold_cycles = 0
    overloaded = False
    overload_cycle = None
    contact_cycle = None
    f_n_at_contact = float('nan')
    max_gap_peak = 0.0
    f_n_history = []
    pen_history = []
    abort_reason = None
    end_reason = f'{args.max_cycles} cycles'
    rows = 0

    with open(csv_path, 'w') as log:
        log.write(csv_header() + '\n')

        for k in range(args.max_cycles):
            t = k * dt

            n_contacts, contact_normal, penetration = arm.contact_summary()
            q_raw, f_raw, t_raw = arm.step_wrench(q_send)
            q_meas = [wrap_pi(q) for q in q_raw]
            # A refusal becomes NaN, which step() treats as no force and the abort check
            # below catches.
            corrected = gravity.compensateAt(np.concatenate([f_raw, t_raw]), q_meas)
            f_tool = corrected[:3] if corrected is not None else np.full(3, math.nan)

            # Action, held across the policy period; tangential motion only while touching
            # (last cycle's contact state, the newest known); no force once overloaded.
            action = holder.value(k)
            kp.gateTangentialChannels(action, cycle.inContact())
            if overloaded:
                action.f_des = 0.0

            r = cycle.step(q_meas, action, f_tool, dt)

            if not overloaded and math.isfinite(r.f_n) and kp.overloadTripped(r.f_n):
                overloaded = True
                overload_cycle = k

            if r.in_contact and contact_cycle is None:
                source.onContact(t)
                contact_cycle = k
                f_n_at_contact = r.f_n

            # HOLD: a per-cycle branch. The previous target is re-sent unchanged.
            if not r.ik_ok or math.isnan(r.w):
                hold_run += 1
                hold_cycles += 1
                hold_run_max = max(hold_run_max, hold_run)
            else:
                hold_run = 0
                q_send = list(r.q_send)

            max_gap = max(abs(wrap_diff_deg(math.degrees(s) - math.degrees(m)))
                          for s, m in zip(q_send, q_meas))
            max_gap_peak = max(max_gap_peak, max_gap)
            qvel = arm.qvel_norm()
            f_n_history.append(r.f_n)
            pen_history.append(penetration)

            log.write(','.join(
                [str(k), f'{r.f_n:.6f}', f'{action.f_des:.6f}', f'{r.vz:.9f}',
                 str(int(r.in_contact)), f'{r.w:.9f}', str(cycle.lastPosRefusedMask())]
                + [f'{q:.9f}' for q in q_meas]
                + [f'{q:.9f}' for q in q_send]
                + [f'{f:.6f}' for f in f_tool]
                + [f'{max_gap:.6f}', str(hold_run)]
                + [f'{t:.3f}', str(int(r.ik_ok)), f'{qvel:.9f}']
                + [str(n_contacts), f'{contact_normal:.6f}', f'{penetration:.9f}']) + '\n')
            rows += 1

            if any_nan(q_meas) or any_nan(f_tool) or any_nan(r.q_send) or math.isnan(r.f_n):
                abort_reason = 'NaN in q_meas, f_tool, q_send or f_n'
            elif abs(r.f_n) > ABORT_F_N:
                abort_reason = f'|f_n| = {abs(r.f_n):.3f} N exceeds {ABORT_F_N} N'
            elif hold_run >= kp.kHoldAbortCycles:
                abort_reason = f'HOLD: {hold_run} consecutive IK failures'
            elif qvel > ABORT_QVEL:
                abort_reason = f'||qvel|| = {qvel:.3f} rad/s exceeds {ABORT_QVEL} rad/s'
            if abort_reason:
                print(f'\nABORT at cycle {k}: {abort_reason}')
                break

            if contact_cycle is None and t >= NO_CONTACT_S:
                end_reason = f'no contact by {NO_CONTACT_S} s'
                break
            # unloadStart() is NaN until contact; the comparison is then False.
            if t > source.unloadStart() + AFTER_UNLOAD_S:
                end_reason = f'unloadStart + {AFTER_UNLOAD_S} s'
                break

    # ── Summary ──────────────────────────────────────────────────────────────
    window = [f for f in f_n_history[-int(round(SUMMARY_WINDOW_S / dt)):] if math.isfinite(f)]
    iv = cycle.interventions()

    print('\n========== SIM RUN SUMMARY ==========')
    print(f'  Cycles run:            {rows}  (CSV rows {rows})')
    print(f'  Ended by:              {"abort" if abort_reason else end_reason}')
    if contact_cycle is None:
        print('  Contact:               NO CONTACT')
    else:
        print(f'  Contact:               yes, at t = {contact_cycle * dt:.3f} s (cycle {contact_cycle})')
        print(f'  f_n at contact:        {f_n_at_contact:.4f} N')
    if window:
        print(f'  f_n last {SUMMARY_WINDOW_S:g} s min/mean/max: '
              f'{min(window):.4f} / {sum(window) / len(window):.4f} / {max(window):.4f} N')
    print(f'  Overload unload:       '
          f'{"YES at cycle " + str(overload_cycle) if overloaded else "no"}')
    print(f'  HOLD cycles:           {hold_cycles}  (longest run {hold_run_max}, '
          f'abort threshold {kp.kHoldAbortCycles})')
    gap_flag = (f'   <<< EXCEEDS kGapAbortDeg = {kp.kGapAbortDeg} deg (not enforced in this run)'
                if max_gap_peak > kp.kGapAbortDeg else f'  (kGapAbortDeg {kp.kGapAbortDeg})')
    print(f'  max_gap_deg peak:      {max_gap_peak:.4f} deg{gap_flag}')
    print(f'  Interventions:         force {iv.force_scaled}, v_tan {iv.v_tan_scaled}, '
          f'omega {iv.omega_scaled}, workspace {iv.workspace_refused}, '
          f'joint vel {iv.joint_vel_scaled}, joint pos {iv.joint_pos_refused}, '
          f'non-finite {iv.non_finite_rejected}')
    print(f'  Contact solref:        ({-solref[0]:g}, {-solref[1]:g})')
    print(f'  Reflex gains:          {gains}')
    t_unload = source.unloadStart()
    settled, settled_text = settled_window(t_unload, dt, f_n_history, pen_history)
    print(f'  Achieved stiffness:    {settled_text}')
    print(f'  Aborted:               {abort_reason or "no"}')
    print('=====================================')

    # The same results, machine-readable, for the drivers that run this script.
    finite_f_n = [abs(f) for f in f_n_history if math.isfinite(f)]
    summary = {
        'csv': os.path.basename(csv_path),
        'scene': scene,
        'cycles': rows,
        'dt_s': dt,
        'end_reason': 'abort' if abort_reason else end_reason,
        'aborted': abort_reason is not None,
        'abort_reason': abort_reason,
        'overloaded': overloaded,
        'overload_t_s': None if overload_cycle is None else overload_cycle * dt,
        'contact_solref': {'stiffness': solref[0], 'damping': solref[1],
                           'written': args.contact_solref_k is not None},
        'reflex_gains': None if args.kp is None else {'kp': args.kp, 'ki': args.ki},
        'profile': {'f_des_n': profile.f_des_n, 'settle_s': profile.settle_s,
                    'wipe_periods': profile.wipe_periods, 'wipe_period_s': profile.wipe_period_s,
                    'stroke_m': profile.stroke_m, 'hold_after_s': profile.hold_after_s},
        't_contact_s': None if contact_cycle is None else contact_cycle * dt,
        'f_n_at_contact': finite_or_none(f_n_at_contact),
        't_unload_s': finite_or_none(t_unload),
        'settled_window': settled,
        'peak_abs_f_n': max(finite_f_n) if finite_f_n else None,
        'hold_cycles': hold_cycles,
        'hold_run_max': hold_run_max,
        'max_gap_deg_peak': max_gap_peak,
        'interventions': {name: getattr(iv, name) for name in (
            'force_scaled', 'v_tan_scaled', 'omega_scaled', 'workspace_refused',
            'joint_vel_scaled', 'joint_pos_refused', 'non_finite_rejected')},
    }
    with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2, allow_nan=False)
        f.write('\n')
    return 1 if abort_reason else 0


if __name__ == '__main__':
    sys.exit(main())
