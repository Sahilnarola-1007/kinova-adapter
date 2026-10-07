#pragma once

// =============================================================================
// ActionSource — where the action comes from when there is no policy yet.
// =============================================================================
// The policy does not exist until Block B. Until then the action is scripted,
// and Step 8 is defined as "full-stack integration with a scripted dummy
// action". So the source is a swappable component from day one:
//
//   ZeroSource      all channels zero                   sanity only
//   ScriptedSource  closed-form functions of t          Steps 1, 3, 4
//   (later) ReplaySource / PolicySource
//
// The chain below this never changes. That is what makes Step 3 a TRANSPORT
// change rather than a LOGIC change: the same ScriptedSource drives the same
// ControlCycle whether feedback came from the mock or from a Gen3 over UDP.
//
// ActionHolder is the 13 Hz -> 1 kHz boundary. One policy output has to serve
// ~77 consecutive cycles; the holder decides what the loop reads in between.
// Step 1 ships ZOH. Step 2 swaps the rule inside fill() and touches nothing
// else.
// =============================================================================

#include "kinova_lowlevel/ControlCycle.hpp"

#include <cstdint>

namespace kinova_lowlevel {

class ActionSource {
public:
    virtual ~ActionSource() = default;
    // t [s], derived from the cycle counter — never the wall clock, so
    // scheduler jitter cannot distort the reference signal.
    virtual Action at(double t) const = 0;
};

class ZeroSource : public ActionSource {
public:
    Action at(double) const override { return Action{}; }
};

// -----------------------------------------------------------------------------
// ScriptedSource — a mean-zero Lissajous, deliberately small.
// -----------------------------------------------------------------------------
// Four properties it has to have, and the fourth is the one that bites:
//
//  1. Non-zero on a linear AND an angular channel, or the task->base rotation
//     and the Jacobian's angular rows are never exercised and the 60 s run
//     measures the cost of doing nothing.
//  2. Well inside clipCartesian, or the clip is doing the control and you have
//     measured a limiter.
//  3. Closed form in t, so it is reproducible and an expected TCP path can be
//     integrated analytically and compared against computeFK(q_send).
//  4. MEAN ZERO. A constant vx = 1 cm/s is 60 cm of drift over the run — on
//     hardware that walks into the workspace boundary or a joint limit partway
//     through and aborts the run at second 40.
//
// Travel from the start pose is amplitude / (pi*f). Integrating A*sin(wt)
// gives (A/w)*(1 - cos wt), and (1 - cos) spans [0, 2] — so the excursion is
// one-signed (the tool only ever moves +x and +y) and reaches twice the
// oscillation's half-swing:
//     vx  0.020 m/s   @ 0.20 Hz  ->  3.18 cm
//     vy  0.020 m/s   @ 0.30 Hz  ->  2.12 cm
//     wx  0.050 rad/s @ 0.15 Hz  ->  6.08 deg
//     wz  0.100 rad/s @ 0.25 Hz  ->  7.30 deg
//
// Every frequency divides 60 s a whole number of times (12, 18, 9, 15), so net
// displacement at the end of a 60 s run is exactly zero, not approximately.
//
// f_des is left at zero: Step 1's clipForce(0.0) zeroes it anyway, and the
// pass-through reflex emits vz = 0. The force channel first matters in Step 2.
// -----------------------------------------------------------------------------
class ScriptedSource : public ActionSource {
public:
    Action at(double t) const override;
};

// -----------------------------------------------------------------------------
// ActionHolder — the policy-rate boundary.
// -----------------------------------------------------------------------------
// Call value() exactly once per cycle, in order. On a policy boundary it pulls
// a fresh action from the source; otherwise it fills.
//
// period_cycles is an INTEGER by design. 1000/13 = 76.92 is not, so taking
// "13 Hz" as given forces a rounding question every cycle. Choosing the cycle
// count instead makes the boundary reproducible from the counter alone, with no
// clock involved — which is what lets MuJoCo use the identical count.
// 77 cycles = 12.987 Hz
// -----------------------------------------------------------------------------
class ActionHolder {
public:
    ActionHolder(const ActionSource& src, uint32_t period_cycles, double dt_s);

    Action value(uint64_t cycle);

private:
    // STEP 2 SWAPS THIS BODY AND NOTHING ELSE.
    // alpha in [0,1) is the fraction of the way through the current policy step.
    Action fill(double alpha) const;

    const ActionSource& src_;
    uint32_t            period_;
    double              dt_s_;
    Action              prev_{};
    Action              curr_{};
};

}  // namespace kinova_lowlevel
