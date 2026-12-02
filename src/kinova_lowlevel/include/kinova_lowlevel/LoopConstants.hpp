#pragma once

/**
 * @file LoopConstants.hpp
 * @brief Tuning constants and per-cycle action rules shared by every runner of
 *        ControlCycle: step1_loop on the arm and the simulation runner.
 *
 * Pure values and pure functions, no state: each runner owns its own overload
 * latch and counters.
 */

#include "kinova_lowlevel/ControlCycle.hpp"

#include <cmath>
#include <cstdint>

namespace kinova_lowlevel {

constexpr double      kLoopPeriodUs = 1000.0;
constexpr double      kDtS          = kLoopPeriodUs * 1e-6;

// Policy-rate boundary, in CYCLES rather than hertz — see ActionSource.hpp for
// why an integer count is the reproducible form. 33 cycles = 30.3 Hz, the rate
// the policy runs at; 33 = 3 x 11, so three wrench samples 11 cycles apart
// tile one policy step exactly.
constexpr uint32_t    kPolicyPeriodCycles = 33;

// Spacing of the wrench samples stacked into one observation. Three samples
// 11 cycles apart span 22 cycles, so all three fall inside one policy period
// and no sample is shared between consecutive observations.
constexpr uint32_t    kWrenchStackSpacingCycles = 11;
static_assert(2 * kWrenchStackSpacingCycles < kPolicyPeriodCycles,
              "three stacked wrench samples must fit inside one policy period");

// --- GAP abort [deg] ---
// Derived on hardware from the single-joint servo rig: steady-state gap ~0.10
// deg, startup transient peak ~0.66 deg [MEASURED, joint 7, n=3]. The transient
// is the binding constraint and 1.5 deg is ~2.3x it. Measured again under
// commanded motion on 6 Oct 2026: max gap 0.30 deg, so ~5x margin at these
// velocities.
//
// Sizing this too LOW is the dangerous direction. Under a first-order servo the
// steady-state gap is proportional to commanded velocity, so a threshold below
// the legitimate gap caps achievable velocity at K times the threshold — the
// arm tracks slower than commanded instead of aborting.
constexpr double      kGapAbortDeg = 1.5;

// --- HOLD abort [consecutive cycles] ---
// Counts consecutive IK failures, not arm motion; resets on any good cycle.
// The servo time constant is ~15.7 ms [INFERRED from hardware, joint 7 only,
// n=3 — not a Kortex specification], about 16 cycles, so the arm needs roughly
// three time constants to settle onto a frozen target. A threshold below ~48
// would abort while the arm is still physically reacting to the hold. 64 is
// four time constants and a tolerable blind window.
//
// hold_run is logged every cycle so this reasoned figure can be replaced by an
// observed distribution.
constexpr uint32_t    kHoldAbortCycles = 64;

// Overload. f_n_max (15 N, SafetyFilter) bounds the force ASKED for; this
// bounds the force MEASURED. Above it the run unloads: f_des is held at zero
// for the rest of the run, so the reflex backs off until contact is lost.
// Stopping the loop instead would leave the arm holding its position, still
// pressing.
constexpr double kForceOverloadN = 40.0;      // [N]

/// Zero the tangential channels while the tool is not touching, so it
/// never slides through free space. The force channel is untouched.
inline void gateTangentialChannels(Action& action, bool in_contact) {
    if (!in_contact) {
        action.vx = action.vy = 0.0;
        action.wx = action.wy = action.wz = 0.0;
    }
}

/// True when a measured normal force exceeds the overload bound. Bounds
/// the force MEASURED; the filter's f_n_max bounds the force ASKED for.
/// A non-finite reading never trips it: NaN fails the comparison on its own,
/// and +inf is a sensor fault, not a measured force.
inline bool overloadTripped(double f_n_meas) {
    return std::isfinite(f_n_meas) && f_n_meas > kForceOverloadN;
}

}  // namespace kinova_lowlevel
