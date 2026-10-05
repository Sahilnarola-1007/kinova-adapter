/**
 * @file test_control_cycle.cpp
 * @brief Unit tests for the per-cycle control chain.
 *
 * These tests need no Kortex mock. ControlCycle depends only on the kinematics
 * and the safety filter, so the whole chain is exercised as pure arithmetic:
 * deterministic, no timing, no transport, no arm.
 *
 * What is tested here is what ControlCycle alone is responsible for — how the
 * twist is assembled, which frame it is rotated through, and how the integrator
 * advances. The filter sites and the damped-least-squares solve have their own
 * test files; duplicating them here would only test them twice.
 */

#include <gtest/gtest.h>

#include "kinova_lowlevel/ControlCycle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

using kinova_lowlevel::Action;
using kinova_lowlevel::ControlCycle;
using kinova_lowlevel::CycleResult;
using kinova_lowlevel::kNumJoints;

constexpr double kDt = 0.001;   // [s] one loop period at 1 kHz

/**
 * A configuration with joints 2, 4 and 6 bent, comfortably inside their limits.
 *
 * The all-zeros configuration is the arm fully extended straight up, which is at
 * or near a boundary singularity: the Jacobian loses rank along the direction of
 * extension, damping dominates, and commanded motion barely appears at the tip.
 * Any test that expects the tip to actually move needs a well-conditioned pose.
 */
std::array<double, kNumJoints> bentConfig() {
    return {0.0, 0.5, 0.0, -1.5, 0.0, 1.0, 0.0};
}

/**
 * Bounds with the workspace box opened wide, everything else left at its real value.
 *
 * The box is a safety-of-last-resort check that zeroes outward motion when the
 * tool is already outside it. That is correct behaviour, but it would silently
 * cancel the very motion these tests are trying to observe — and it cancels per
 * axis, so it would break the symmetry the frame-rotation test depends on. The
 * force, velocity and joint limits stay as they are, because they are part of
 * the chain under test.
 */
SafetyBounds permissiveBounds() {
    SafetyBounds b;
    b.ws_x_min = -10.0;  b.ws_x_max = 10.0;
    b.ws_y_min = -10.0;  b.ws_y_max = 10.0;
    b.ws_z_min = -10.0;  b.ws_z_max = 10.0;
    return b;
}

/// Exact 90-degree rotation about z, built by hand so the entries are 0 and 1
/// rather than cos(pi/2) = 6.1e-17.
Eigen::Matrix3d rotZ90() {
    Eigen::Matrix3d R;
    R << 0.0, -1.0, 0.0,
         1.0,  0.0, 0.0,
         0.0,  0.0, 1.0;
    return R;
}

/// A measurement with one joint corrupted. Forward kinematics is built from
/// sines and cosines of every joint, so a single NaN propagates through the whole
/// pose and the whole Jacobian.
std::array<double, kNumJoints> corruptedMeasurement() {
    auto q = bentConfig();
    q[3] = std::numeric_limits<double>::quiet_NaN();
    return q;
}

}  // namespace

// -----------------------------------------------------------------------------
// The quiet case
// -----------------------------------------------------------------------------

// A zero action asks for no motion on any axis, so the target must come back
// exactly as it went in. Catches a stray constant anywhere in the chain, an
// uninitialised element of the twist, or a reflex that returns something when it
// should return nothing.
TEST(ControlCycle, ZeroActionLeavesTargetAtSeed) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    const CycleResult r = cycle.step(q0, Action{}, 0.0, kDt);

    ASSERT_TRUE(r.ik_ok);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
}

// Same thing sustained. A per-cycle bias too small to see once is obvious after
// a thousand cycles, which is one second of real operation.
TEST(ControlCycle, ZeroActionDoesNotDriftOverAThousandCycles) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    CycleResult r;
    for (int k = 0; k < 1000; ++k) {
        r = cycle.step(q0, Action{}, 0.0, kDt);
        ASSERT_TRUE(r.ik_ok) << "cycle " << k;
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
}

// -----------------------------------------------------------------------------
// The integrator is anchored on the command, not the measurement
// -----------------------------------------------------------------------------

// Hold the measurement still and keep asking for the same motion. The target must
// walk away from the measurement, one step per cycle, without limit.
//
// This is the test that pins the anchor choice. If the integrator were rewritten
// to add the step onto the measured position instead of onto the previous target,
// a frozen measurement would produce a frozen target one step out and it would
// stay there forever. That mistake is not hypothetical: it cost ~96% of the
// commanded amplitude when it was in the code, and it is invisible in any test
// that only runs one cycle.
TEST(ControlCycle, TargetAdvancesEveryCycleFromPreviousTarget) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;   // [m/s]

    const CycleResult first = cycle.step(q0, a, 0.0, kDt);
    ASSERT_TRUE(first.ik_ok);

    std::array<double, kNumJoints> step_one{};
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        step_one[i] = first.q_send[i] - q0[i];
    }

    // At least one joint must have moved, or the rest of the test proves nothing.
    double largest = 0.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        largest = std::max(largest, std::abs(step_one[i]));
    }
    ASSERT_GT(largest, 1e-12) << "no joint moved; the configuration may be singular";

    // Nine more cycles against the same frozen measurement. The Jacobian is
    // identical each time, so the step is identical each time, so after ten
    // cycles the target must sit exactly ten steps away.
    CycleResult r;
    for (int k = 0; k < 9; ++k) {
        r = cycle.step(q0, a, 0.0, kDt);
        ASSERT_TRUE(r.ik_ok) << "cycle " << k;
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_NEAR(r.q_send[i] - q0[i], 10.0 * step_one[i], 1e-12) << "joint " << i;
    }
}

// -----------------------------------------------------------------------------
// Holding on a failed solve
// -----------------------------------------------------------------------------

// A corrupted measurement makes the Jacobian non-finite. The solve then reports
// failure and manipulability reports NaN, and those two mean different things:
// failure says no joint velocity could be produced, NaN says the Jacobian could
// not be evaluated at all. Zero manipulability would instead be a real reading —
// an arm genuinely at a singularity — so collapsing NaN to zero would make every
// bad frame look like a geometry problem.
TEST(ControlCycle, CorruptMeasurementReportsFailureAndNaNManipulability) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    const CycleResult r = cycle.step(corruptedMeasurement(), a, 0.0, kDt);

    EXPECT_FALSE(r.ik_ok);
    EXPECT_TRUE(std::isnan(r.w));
}

// While the solve is failing the target must not move at all. The loop holds the
// arm by re-sending the previous target, so the target it is handed has to be the
// one that was already on the wire.
TEST(ControlCycle, TargetIsFrozenForTheWholeHold) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    // A few good cycles first, so the target is somewhere other than the seed and
    // "frozen" is distinguishable from "never moved".
    CycleResult good;
    for (int k = 0; k < 5; ++k) {
        good = cycle.step(q0, a, 0.0, kDt);
        ASSERT_TRUE(good.ik_ok);
    }
    const auto frozen = good.q_send;

    for (int k = 0; k < 50; ++k) {
        const CycleResult r = cycle.step(corruptedMeasurement(), a, 0.0, kDt);
        ASSERT_FALSE(r.ik_ok) << "cycle " << k;
        for (std::size_t i = 0; i < kNumJoints; ++i) {
            EXPECT_DOUBLE_EQ(r.q_send[i], frozen[i]) << "cycle " << k << ", joint " << i;
        }
    }
}

// The cycle after a hold ends must move by one step, not by the whole hold.
//
// ControlCycle keeps the target internally and the loop keeps its own copy in
// degrees, and the two are only reconciled on a successful cycle. If the
// integrator advanced during a hold, the internal target would run ahead of the
// commanded one by one step per held cycle, with no path back — the integrator
// reads only its own previous value. The first good cycle would then hand over
// the entire accumulated difference in a single assignment: a step change in the
// command, at 1 kHz, straight to the servo.
//
// The expected step is measured rather than assumed. The measurement handed in
// before and after the hold is the same, so the Jacobian is the same and the
// step is the same to the last bit — which makes a fifty-cycle integration error
// show up as fifty times the allowed movement rather than as a near miss.
TEST(ControlCycle, FirstCycleAfterHoldAdvancesByExactlyOneStep) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    // One good cycle establishes what a single step is worth at this pose.
    const CycleResult first = cycle.step(q0, a, 0.0, kDt);
    ASSERT_TRUE(first.ik_ok);

    std::array<double, kNumJoints> step_one{};
    double largest = 0.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        step_one[i] = first.q_send[i] - q0[i];
        largest = std::max(largest, std::abs(step_one[i]));
    }
    ASSERT_GT(largest, 1e-12) << "no joint moved; the configuration may be singular";

    CycleResult r = first;
    for (int k = 0; k < 50; ++k) {
        r = cycle.step(corruptedMeasurement(), a, 0.0, kDt);
        ASSERT_FALSE(r.ik_ok) << "cycle " << k;
    }
    const auto before_recovery = r.q_send;

    const CycleResult recovered = cycle.step(q0, a, 0.0, kDt);
    ASSERT_TRUE(recovered.ik_ok);

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_NEAR(recovered.q_send[i] - before_recovery[i], step_one[i], 1e-12)
            << "joint " << i
            << ": the first cycle after a hold must advance by one step. A larger"
               " move means the integrator kept running while the solve was"
               " failing, and the whole accumulated difference arrived at once";
    }
}

// -----------------------------------------------------------------------------
// The chain produces the motion that was asked for
// -----------------------------------------------------------------------------

// Command a steady 10 mm/s along x for one second and check the tool actually
// travelled about 10 mm along x, and barely anywhere else.
//
// This is the only test that exercises forward kinematics, the Jacobian, the
// solve and the integrator together against a physical quantity. Everything
// before it could pass with a transposed rotation or a sign error somewhere in
// the middle; this one could not.
//
// The measurement is fed back from the previous target, which stands in for a
// servo with no lag. That keeps the Jacobian evaluated near where the arm
// actually is, so the test measures the chain rather than the growing gap
// between a fixed linearisation point and a moving target.
//
// The distance tolerance is wide on purpose. Damping in the solve trades
// accuracy for conditioning, so the tool always travels slightly less far than
// commanded, and how much less depends on the damping constant and the pose.
// The off-axis bound is expressed relative to the distance travelled, which is
// what makes the test about direction rather than about magnitude.
TEST(ControlCycle, CommandedVelocityMovesTheToolAlongThatAxis) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    const KinovaKinematics kin(0.113);
    const Eigen::Vector3d p_start = kin.getPosition(kin.computeFK(q0));

    Action a;
    a.vx = 0.01;   // [m/s]

    auto q_meas = q0;
    for (int k = 0; k < 1000; ++k) {   // 1000 cycles = 1 s
        const CycleResult r = cycle.step(q_meas, a, 0.0, kDt);
        ASSERT_TRUE(r.ik_ok) << "cycle " << k;
        q_meas = r.q_send;
    }

    const Eigen::Vector3d p_end = kin.getPosition(kin.computeFK(q_meas));
    const Eigen::Vector3d moved = p_end - p_start;

    const double expected = 0.01;   // [m]
    EXPECT_GT(moved.x(), 0.5 * expected)
        << "the tool barely moved; damping may be dominating at this pose";
    EXPECT_LT(moved.x(), 1.2 * expected)
        << "the tool moved further than commanded";

    EXPECT_LT(std::abs(moved.y()), 0.25 * moved.x()) << "unexpected motion along y";
    EXPECT_LT(std::abs(moved.z()), 0.25 * moved.x()) << "unexpected motion along z";
}

// The task frame must rotate the angular half of the twist as well as the linear
// half.
//
// Rather than measuring a rotation at the tool, this compares two chains that
// should be asking for exactly the same thing. A 90-degree turn about z carries
// the task x axis onto the base y axis, so a request along task x through that
// frame is the same base-frame request as one along base y through no frame at
// all. Both the linear and the angular channel are given values, so the targets
// agree only if both halves were rotated.
//
// Angular velocity is a vector and rotates like one; there is no orientation
// representation involved and nothing to compose. Rotating only the linear half
// is the failure this test exists for, and it is silent in every other test
// here: the tool would travel correctly and turn wrongly, with nothing reported.
TEST(ControlCycle, TaskFrameRotatesLinearAndAngularHalvesAlike) {
    const auto q0 = bentConfig();

    ControlCycle in_base(q0, permissiveBounds());
    ControlCycle in_task(q0, permissiveBounds());
    in_task.setTaskFrame(rotZ90());

    Action along_base_y;
    along_base_y.vy = 0.01;   // [m/s]
    along_base_y.wy = 0.10;   // [rad/s]

    Action along_task_x;
    along_task_x.vx = 0.01;
    along_task_x.wx = 0.10;

    const CycleResult base = in_base.step(q0, along_base_y, 0.0, kDt);
    const CycleResult task = in_task.step(q0, along_task_x, 0.0, kDt);

    ASSERT_TRUE(base.ik_ok);
    ASSERT_TRUE(task.ik_ok);

    // Confirm the request was large enough to move something, so that two equal
    // but motionless results cannot pass.
    double largest = 0.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        largest = std::max(largest, std::abs(base.q_send[i] - q0[i]));
    }
    ASSERT_GT(largest, 1e-12);

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_NEAR(task.q_send[i], base.q_send[i], 1e-12)
            << "joint " << i
            << ": the two requests are the same motion in base coordinates, so the"
               " targets must agree — one half of the twist was not rotated";
    }
}

// -----------------------------------------------------------------------------
// Safety activity reaches the caller
// -----------------------------------------------------------------------------

// Every limit that fires must be visible from outside, because a run can only be
// reported as free of bound violations if the thing counting them is known to
// work. A counter that never moves is indistinguishable from a run that never
// needed it.
TEST(ControlCycle, LimitsThatFireAreCounted) {
    const auto q0 = bentConfig();

    SafetyBounds bounds = permissiveBounds();
    bounds.ws_x_max = -100.0;   // the tool is outside the box in x by construction

    ControlCycle cycle(q0, bounds);

    Action a;
    a.f_des = 1.0e6;   // [N] far beyond the force limit
    a.vx    = 0.01;    // outward along the axis the box now refuses

    const CycleResult r = cycle.step(q0, a, 0.0, kDt);
    ASSERT_TRUE(r.ik_ok) << "a refusal is not a solver failure";

    EXPECT_GT(cycle.interventions().force_scaled, 0u);
    EXPECT_GT(cycle.interventions().workspace_refused, 0u);
    EXPECT_GT(cycle.interventions().total(), 0u);
}

// A corrupted action is absorbed by the limits rather than reported as a failure:
// the twist is rejected and replaced with zero, so the solve succeeds on a
// request for no motion. The arm therefore stops, which is the right thing to do,
// but it stops without the solve reporting anything wrong. The intervention
// counter is the only record that it happened.
//
// This is recorded as a test because the behaviour is easy to misremember when
// reading a log: a frozen arm with a successful solve and finite manipulability
// looks like an arm that was asked to stay still.
TEST(ControlCycle, CorruptActionStopsTheArmWithoutReportingFailure) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = std::numeric_limits<double>::quiet_NaN();

    const CycleResult r = cycle.step(q0, a, 0.0, kDt);

    EXPECT_TRUE(r.ik_ok);
    EXPECT_FALSE(std::isnan(r.w));
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
    EXPECT_GT(cycle.interventions().non_finite_rejected, 0u);
}
