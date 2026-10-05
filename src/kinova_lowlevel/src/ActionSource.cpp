#include "kinova_lowlevel/ActionSource.hpp"

#include <cmath>

namespace kinova_lowlevel {

namespace {
constexpr double kTwoPi = 6.283185307179586;

// Amplitudes and frequencies — see the table in ActionSource.hpp.
constexpr double kVxAmp = 0.020;   // [m/s]
constexpr double kVxF   = 0.20;    // [Hz]
constexpr double kVyAmp = 0.020;   // [m/s]
constexpr double kVyF   = 0.30;    // [Hz]
constexpr double kWxAmp = 0.050;   // [rad/s]
constexpr double kWxF   = 0.15;    // [Hz]
constexpr double kWzAmp = 0.100;   // [rad/s]
constexpr double kWzF   = 0.25;    // [Hz]
}  // namespace

Action ScriptedSource::at(double t) const {
    Action a;
    a.f_des = 0.0;                                      // [N]  Step 2 uses this
    a.vx    = kVxAmp * std::sin(kTwoPi * kVxF * t);     // [m/s]
    a.vy    = kVyAmp * std::sin(kTwoPi * kVyF * t);     // [m/s]
    a.wx    = kWxAmp * std::sin(kTwoPi * kWxF * t);     // [rad/s]
    a.wy    = 0.0;                                      // [rad/s]
    a.wz    = kWzAmp * std::sin(kTwoPi * kWzF * t);     // [rad/s]
    return a;
}

ActionHolder::ActionHolder(const ActionSource& src, uint32_t period_cycles, double dt_s)
    : src_(src), period_(period_cycles ? period_cycles : 1u), dt_s_(dt_s) {}

Action ActionHolder::value(uint64_t cycle) {
    const uint32_t phase = static_cast<uint32_t>(cycle % period_);
    if (phase == 0u) {
        prev_ = curr_;
        curr_ = src_.at(static_cast<double>(cycle) * dt_s_);
    }
    return fill(static_cast<double>(phase) / static_cast<double>(period_));
}

// -----------------------------------------------------------------------------
// STEP 1: zero-order hold. Holds the newest action flat, then jumps.
// No lag, but a velocity discontinuity every policy step.
//
// STEP 2 replaces the body. Linear interpolation would be:
//     blend(prev_, curr_, alpha)
// which is smooth but reaches each policy value exactly when the next arrives
// — one full policy period of lag, permanently. Whichever rule is chosen goes
// in the manifest and must be byte-identical in sim and on hardware, or the
// frozen policy is driving a different plant than it trained against.
// -----------------------------------------------------------------------------
Action ActionHolder::fill(double alpha) const {
    (void)alpha;
    (void)prev_;
    return curr_;
}

}  // namespace kinova_lowlevel
