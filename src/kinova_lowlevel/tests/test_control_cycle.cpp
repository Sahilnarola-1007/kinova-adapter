/**
 * @file test_control_cycle.cpp
 * @brief Unit tests for the per-cycle control chain. No robot, no SDK, no mock.
 *
 * What each test checks, why and how: tests/test_control_cycle.md.
 *
 * Force input. step() takes the raw sensor vector f_tool [N], tool frame, and
 * computes f_n = -(R_base_tool^T * z_task) . f_tool. Most tests that apply a
 * force set the task frame to the tool's own rotation, so that task +z is tool
 * +z and f_tool = (0, 0, -F) is a press of F newtons — the same reading the
 * sensor gives when pushed toward the flange. That keeps the numbers simple;
 * the real loop uses a frame taken from the surface instead.
 */

#include <gtest/gtest.h>

#include "kinova_lowlevel/ControlCycle.hpp"
#include "kinova_lowlevel/MockSurface.hpp"
#include "kinova_lowlevel/SurfaceTaskSource.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

using kinova_lowlevel::Action;
using kinova_lowlevel::ControlCycle;
using kinova_lowlevel::CycleResult;
using kinova_lowlevel::kNumJoints;

constexpr double kDt   = 0.001;   // [s] one loop period at 1 kHz
constexpr double kTool = 0.113;   // [m] flange-to-tip, same as ControlCycle's default

/// No force on the sensor.
const Eigen::Vector3d kNoForce = Eigen::Vector3d::Zero();

/// A bent, well-conditioned arm pose; the all-zero pose is singular.
std::array<double, kNumJoints> bentConfig() {
    return {0.0, 0.5, 0.0, -1.5, 0.0, 1.0, 0.0};
}

/// Real safety limits, with the workspace box opened wide so it cannot cancel test motion.
SafetyBounds permissiveBounds() {
    SafetyBounds b;
    b.ws_x_min = -10.0;  b.ws_x_max = 10.0;
    b.ws_y_min = -10.0;  b.ws_y_max = 10.0;
    b.ws_z_min = -10.0;  b.ws_z_max = 10.0;
    return b;
}

/// Exact 90-degree rotation about z.
Eigen::Matrix3d rotZ90() {
    Eigen::Matrix3d R;
    R << 0.0, -1.0, 0.0,
         1.0,  0.0, 0.0,
         0.0,  0.0, 1.0;
    return R;
}

/// bentConfig() with one joint set to NaN: a broken feedback packet.
std::array<double, kNumJoints> corruptedMeasurement() {
    auto q = bentConfig();
    q[3] = std::numeric_limits<double>::quiet_NaN();
    return q;
}

/// Tool orientation at q: the rotation that carries tool axes into base axes.
/// Passed to setTaskFrame() so that task +z is tool +z.
Eigen::Matrix3d R_tool(const std::array<double, kNumJoints>& q) {
    const KinovaKinematics kin(kTool);
    return kin.getRotation(kin.computeFK(q));
}

}  // namespace

// ---- The quiet case ----

// Asking for nothing moves nothing. See test_control_cycle.md #1.
TEST(ControlCycle, ZeroActionLeavesTargetAtSeed) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    const CycleResult r = cycle.step(q0, Action{}, kNoForce, kDt);

    ASSERT_TRUE(r.ik_ok);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
}

// Asking for nothing 1000 times still moves nothing. See test_control_cycle.md #2.
TEST(ControlCycle, ZeroActionDoesNotDriftOverAThousandCycles) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    CycleResult r;
    for (int k = 0; k < 1000; ++k) {
        r = cycle.step(q0, Action{}, kNoForce, kDt);
        ASSERT_TRUE(r.ik_ok) << "cycle " << k;
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
}

// ---- The integrator is anchored on the command, not the measurement ----

// Each cycle adds one step to the last target, not to the measurement. See test_control_cycle.md #3.
TEST(ControlCycle, TargetAdvancesEveryCycleFromPreviousTarget) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;   // [m/s]

    const CycleResult first = cycle.step(q0, a, kNoForce, kDt);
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

    // Nine more cycles with the same frozen measurement: ten equal steps in total.
    CycleResult r;
    for (int k = 0; k < 9; ++k) {
        r = cycle.step(q0, a, kNoForce, kDt);
        ASSERT_TRUE(r.ik_ok) << "cycle " << k;
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_NEAR(r.q_send[i] - q0[i], 10.0 * step_one[i], 1e-12) << "joint " << i;
    }
}

// ---- Holding on a failed solve ----

// A broken measurement is reported, not hidden. See test_control_cycle.md #4.
TEST(ControlCycle, CorruptMeasurementReportsFailureAndNaNManipulability) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    const CycleResult r = cycle.step(corruptedMeasurement(), a, kNoForce, kDt);

    EXPECT_FALSE(r.ik_ok);
    EXPECT_TRUE(std::isnan(r.w));
}

// While the measurement is broken, the target does not move. See test_control_cycle.md #5.
TEST(ControlCycle, TargetIsFrozenForTheWholeHold) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    // A few good cycles first, so "frozen" differs from "never moved".
    CycleResult good;
    for (int k = 0; k < 5; ++k) {
        good = cycle.step(q0, a, kNoForce, kDt);
        ASSERT_TRUE(good.ik_ok);
    }
    const auto frozen = good.q_send;

    for (int k = 0; k < 50; ++k) {
        const CycleResult r = cycle.step(corruptedMeasurement(), a, kNoForce, kDt);
        ASSERT_FALSE(r.ik_ok) << "cycle " << k;
        for (std::size_t i = 0; i < kNumJoints; ++i) {
            EXPECT_DOUBLE_EQ(r.q_send[i], frozen[i]) << "cycle " << k << ", joint " << i;
        }
    }
}

// After a broken spell, the arm does not jump. See test_control_cycle.md #6.
TEST(ControlCycle, FirstCycleAfterHoldAdvancesByExactlyOneStep) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = 0.01;

    // One good cycle establishes what a single step is worth at this pose.
    const CycleResult first = cycle.step(q0, a, kNoForce, kDt);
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
        r = cycle.step(corruptedMeasurement(), a, kNoForce, kDt);
        ASSERT_FALSE(r.ik_ok) << "cycle " << k;
    }
    const auto before_recovery = r.q_send;

    const CycleResult recovered = cycle.step(q0, a, kNoForce, kDt);
    ASSERT_TRUE(recovered.ik_ok);

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_NEAR(recovered.q_send[i] - before_recovery[i], step_one[i], 1e-12)
            << "joint " << i
            << ": the first cycle after a hold must advance by one step. A larger"
               " move means the integrator kept running while the solve was"
               " failing, and the whole accumulated difference arrived at once";
    }
}

// ---- The chain produces the motion that was asked for ----

// 10 mm/s along x for 1 s moves the tool about 10 mm along x. See test_control_cycle.md #7.
TEST(ControlCycle, CommandedVelocityMovesTheToolAlongThatAxis) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    const KinovaKinematics kin(kTool);
    const Eigen::Vector3d p_start = kin.getPosition(kin.computeFK(q0));

    Action a;
    a.vx = 0.01;   // [m/s]

    auto q_meas = q0;
    for (int k = 0; k < 1000; ++k) {   // 1000 cycles = 1 s
        const CycleResult r = cycle.step(q_meas, a, kNoForce, kDt);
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

// The task frame turns both the linear and the angular part of the command. See test_control_cycle.md #8.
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

    const CycleResult base = in_base.step(q0, along_base_y, kNoForce, kDt);
    const CycleResult task = in_task.step(q0, along_task_x, kNoForce, kDt);

    ASSERT_TRUE(base.ik_ok);
    ASSERT_TRUE(task.ik_ok);

    // The request must move something, or two motionless results would pass.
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

// ---- Safety activity reaches the caller ----

// When a safety limit acts, the counter shows it. See test_control_cycle.md #9.
TEST(ControlCycle, LimitsThatFireAreCounted) {
    const auto q0 = bentConfig();

    SafetyBounds bounds = permissiveBounds();
    bounds.ws_x_max = -100.0;   // the tool is outside the box in x by construction

    ControlCycle cycle(q0, bounds);

    Action a;
    a.f_des = 1.0e6;   // [N] far beyond the force limit
    a.vx    = 0.01;    // outward along the axis the box now refuses

    const CycleResult r = cycle.step(q0, a, kNoForce, kDt);
    ASSERT_TRUE(r.ik_ok) << "a refusal is not a solver failure";

    EXPECT_GT(cycle.interventions().force_scaled, 0u);
    EXPECT_GT(cycle.interventions().workspace_refused, 0u);
    EXPECT_GT(cycle.interventions().total(), 0u);
}

// A NaN in the action stops the arm and is counted. See test_control_cycle.md #10.
TEST(ControlCycle, CorruptActionStopsTheArmWithoutReportingFailure) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());

    Action a;
    a.vx = std::numeric_limits<double>::quiet_NaN();

    const CycleResult r = cycle.step(q0, a, kNoForce, kDt);

    EXPECT_TRUE(r.ik_ok);
    EXPECT_FALSE(std::isnan(r.w));
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]) << "joint " << i;
    }
    EXPECT_GT(cycle.interventions().non_finite_rejected, 0u);
}

// ==== Admittance reflex and approach switch ====

namespace {

// Copies of values set inside ControlCycle.hpp; keep the two in step.
constexpr double kKp        = 0.0003;   // [m/s per N]
constexpr double kFOn       = 1.0;      // [N] contact on at or above this
constexpr double kFOff      = 0.5;      // [N] contact off below this

// Set explicitly with setApproachSpeed() in every test that checks it, so the
// tests do not depend on the default, which is tuned for hardware.
constexpr double kApproach  = 0.02;     // [m/s] along task +z
constexpr double kReflexMax = 0.02;     // [m/s] reflex output limit

constexpr double kVzTol = 1e-12;        // [m/s]
constexpr double kFnTol = 1e-9;         // [N]

// [N] Offset used to probe the contact thresholds from either side. Far above
// the ~1e-16 N round-off of the force projection, far below the ~0.5 N sensor
// noise. It pins WHERE each threshold sits, not whether the comparison is >=
// or >: that difference is unobservable on hardware. See test_control_cycle.md #18.
constexpr double kThreshEps = 1e-9;

/// Task frame with z pointing straight down: a half turn about x.
Eigen::Matrix3d taskZDown() {
    Eigen::Matrix3d R;
    R << 1.0,  0.0,  0.0,
         0.0, -1.0,  0.0,
         0.0,  0.0, -1.0;
    return R;
}

bool sameTarget(const CycleResult& r, const std::array<double, kNumJoints>& q) {
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        if (r.q_send[i] != q[i]) return false;
    }
    return true;
}

}  // namespace

// ---- No force asked for ----

// No force asked and no contact: the axis stays still. See test_control_cycle.md #11.
TEST(ControlCycle, ZeroForceCommandWithoutContactDoesNotMove) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));

    for (const double f : {0.0, 0.3, 0.9}) {
        const CycleResult r = cycle.step(q0, Action{}, Eigen::Vector3d(0.0, 0.0, -f), kDt);
        ASSERT_TRUE(r.ik_ok);
        EXPECT_EQ(r.vz, 0.0) << "force " << f;
        EXPECT_FALSE(r.in_contact) << "force " << f;
        EXPECT_TRUE(sameTarget(r, q0)) << "force " << f;
    }
}

// No force asked while pressing: back off, then stop. See test_control_cycle.md #12.
TEST(ControlCycle, ZeroForceCommandInContactBacksOffThenStops) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    CycleResult r = cycle.step(q0, Action{}, Eigen::Vector3d(0.0, 0.0, -5.0), kDt);
    ASSERT_TRUE(r.ik_ok);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, -kKp * 5.0, kVzTol);
    EXPECT_FALSE(sameTarget(r, q0)) << "the target did not move while unloading";

    const auto before = r.q_send;
    r = cycle.step(q0, Action{}, Eigen::Vector3d(0.0, 0.0, -0.2), kDt);
    EXPECT_FALSE(r.in_contact);
    EXPECT_EQ(r.vz, 0.0);
    EXPECT_TRUE(sameTarget(r, before));
}

// A negative force command is the same as zero. See test_control_cycle.md #13.
TEST(ControlCycle, NegativeForceCommandBehavesLikeZero) {
    const auto q0 = bentConfig();

    ControlCycle negative(q0, permissiveBounds());
    ControlCycle zero(q0, permissiveBounds());
    negative.setTaskFrame(R_tool(q0));
    zero.setTaskFrame(R_tool(q0));

    Action a;
    a.f_des = -7.0;

    CycleResult rn = negative.step(q0, a, kNoForce, kDt);
    EXPECT_EQ(rn.vz, 0.0);
    EXPECT_TRUE(sameTarget(rn, q0));

    const Eigen::Vector3d press4(0.0, 0.0, -4.0);
    rn = negative.step(q0, a, press4, kDt);
    const CycleResult rz = zero.step(q0, Action{}, press4, kDt);
    EXPECT_LT(rn.vz, 0.0);
    EXPECT_EQ(rn.vz, rz.vz);
    EXPECT_TRUE(sameTarget(rn, rz.q_send));
}

// ---- Approach ----

// Before contact the axis moves at the set approach speed. See test_control_cycle.md #14.
TEST(ControlCycle, ApproachesAtFixedSpeedBeforeContact) {
    const auto q0 = bentConfig();

    for (const double f_des : {2.0, 5.0, 12.0}) {
        ControlCycle cycle(q0, permissiveBounds());
        cycle.setApproachSpeed(kApproach);
        Action a;
        a.f_des = f_des;

        const CycleResult r = cycle.step(q0, a, kNoForce, kDt);
        ASSERT_TRUE(r.ik_ok);
        EXPECT_FALSE(r.in_contact);
        EXPECT_NEAR(r.vz, kApproach, kVzTol) << "f_des " << f_des;
    }
}

// The approach really moves the tool along task z. See test_control_cycle.md #15.
TEST(ControlCycle, ApproachMovesTheToolAlongTaskZ) {
    const auto q0 = bentConfig();
    const KinovaKinematics kin(kTool);
    const Eigen::Vector3d p_start = kin.getPosition(kin.computeFK(q0));

    Action a;
    a.f_des = 5.0;

    const double expected = kApproach * 1000 * kDt;   // [m] over one second

    for (const bool z_down : {false, true}) {
        ControlCycle cycle(q0, permissiveBounds());
        cycle.setApproachSpeed(kApproach);
        if (z_down) cycle.setTaskFrame(taskZDown());

        auto q_meas = q0;
        for (int k = 0; k < 1000; ++k) {
            const CycleResult r = cycle.step(q_meas, a, kNoForce, kDt);
            ASSERT_TRUE(r.ik_ok) << "cycle " << k;
            q_meas = r.q_send;
        }

        const Eigen::Vector3d moved = kin.getPosition(kin.computeFK(q_meas)) - p_start;
        const double along = z_down ? -moved.z() : moved.z();

        EXPECT_GT(along, 0.5 * expected) << "z_down " << z_down;
        EXPECT_LT(along, 1.2 * expected) << "z_down " << z_down;
        EXPECT_LT(std::abs(moved.x()), 0.25 * along) << "z_down " << z_down;
        EXPECT_LT(std::abs(moved.y()), 0.25 * along) << "z_down " << z_down;
    }
}

// ---- Reflex ----

// Too little force: press. Too much: back off. See test_control_cycle.md #16.
TEST(ControlCycle, ReflexPressesWhenForceIsLowAndBacksOffWhenHigh) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = 5.0;

    CycleResult r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -3.0), kDt);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, kKp * 2.0, kVzTol);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -8.0), kDt);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, -kKp * 3.0, kVzTol);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -5.0), kDt);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, 0.0, kVzTol);
}

// The reflex aims at the limited force, never the raw command. See test_control_cycle.md #17.
TEST(ControlCycle, ReflexRegulatesToTheLimitedForce) {
    const auto q0 = bentConfig();
    const SafetyBounds bounds = permissiveBounds();
    ControlCycle cycle(q0, bounds);
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = 100.0;

    const CycleResult r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -5.0), kDt);
    EXPECT_NEAR(r.vz, kKp * (bounds.f_n_max - 5.0), kVzTol);
    EXPECT_EQ(cycle.interventions().force_scaled, 1u);
}

// ---- Contact switch ----

// Contact on at 1.0 N, off below 0.5 N. See test_control_cycle.md #18.
// Each threshold is probed kThreshEps either side, never exactly on it: the
// projection inside step() leaves f_n one ulp off the input, so an exact probe
// tests floating-point round-off, not the switch.
TEST(ControlCycle, ContactTurnsOnAndOffAtDifferentForces) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);
    cycle.setApproachSpeed(kApproach);

    Action a;
    a.f_des = 5.0;

    const double in_band = 0.5 * (kFOn + kFOff);

    // Coming up from free space: the band, and just below f_on, are still free space.
    CycleResult r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -in_band), kDt);
    EXPECT_FALSE(r.in_contact);
    EXPECT_NEAR(r.vz, kApproach, kVzTol);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -(kFOn - kThreshEps)), kDt);
    EXPECT_FALSE(r.in_contact) << "contact must stay off just below f_on; read f_n = " << r.f_n;
    EXPECT_NEAR(r.vz, kApproach, kVzTol);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -(kFOn + kThreshEps)), kDt);
    EXPECT_TRUE(r.in_contact) << "contact must turn on just above f_on; read f_n = " << r.f_n;

    // Coming down from contact: the same band, and just above f_off, are still contact.
    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -in_band), kDt);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, kKp * (5.0 - in_band), kVzTol);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -(kFOff + kThreshEps)), kDt);
    EXPECT_TRUE(r.in_contact) << "contact must hold just above f_off; read f_n = " << r.f_n;

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -(kFOff - kThreshEps)), kDt);
    EXPECT_FALSE(r.in_contact) << "contact must drop just below f_off; read f_n = " << r.f_n;
    EXPECT_NEAR(r.vz, kApproach, kVzTol);
}

// A force wobbling at 1.0 N switches contact once, not every cycle. See test_control_cycle.md #19.
TEST(ControlCycle, ForceHoveringAtTheThresholdSwitchesOnce) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = 5.0;

    int switches = 0;
    bool last = false;
    for (int k = 0; k < 200; ++k) {
        const double f = (k % 2 == 0) ? kFOn - 0.1 : kFOn + 0.1;
        const CycleResult r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -f), kDt);
        if (r.in_contact != last) ++switches;
        last = r.in_contact;
    }
    EXPECT_EQ(switches, 1);
    EXPECT_TRUE(last);
}

// ---- Integral ----

// The integral uses the real dt, not a fixed number. See test_control_cycle.md #20.
TEST(ControlCycle, IntegralUsesTheDtArgument) {
    const auto q0 = bentConfig();
    const double ki = 0.01;

    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, ki);

    Action a;
    a.f_des = 5.0;
    const double e = 2.0;   // [N] with a measured 3 N
    const Eigen::Vector3d press3(0.0, 0.0, -3.0);

    CycleResult r = cycle.step(q0, a, press3, 0.001);
    EXPECT_NEAR(r.vz, kKp * e + ki * (e * 0.001), kVzTol);

    r = cycle.step(q0, a, press3, 0.075);
    EXPECT_NEAR(r.vz, kKp * e + ki * (e * 0.001 + e * 0.075), kVzTol);
}

// Losing contact clears the integral. See test_control_cycle.md #21.
TEST(ControlCycle, ContactLostReturnsToApproachWithZeroIntegral) {
    const auto q0 = bentConfig();
    const double ki = 0.01;

    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, ki);
    cycle.setApproachSpeed(kApproach);

    Action a;
    a.f_des = 5.0;
    const Eigen::Vector3d press3(0.0, 0.0, -3.0);

    const CycleResult first = cycle.step(q0, a, press3, kDt);
    ASSERT_TRUE(first.in_contact);

    CycleResult r = first;
    for (int k = 0; k < 500; ++k) {
        r = cycle.step(q0, a, press3, kDt);
    }
    ASSERT_GT(r.vz, first.vz + 1e-6) << "the integral never built up, so the test proves nothing";

    r = cycle.step(q0, a, kNoForce, kDt);
    EXPECT_FALSE(r.in_contact);
    EXPECT_NEAR(r.vz, kApproach, kVzTol);

    r = cycle.step(q0, a, press3, kDt);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, first.vz, kVzTol)
        << "the first cycle of a new contact must look like the first cycle of the old one";
}

// The integral stops growing when the output is at its limit. See test_control_cycle.md #22.
TEST(ControlCycle, IntegralDoesNotWindUpAtTheOutputLimit) {
    const auto q0 = bentConfig();

    Action a;
    a.f_des = 12.0;

    for (const double f_pinned : {2.0, 22.0}) {   // 10 N short, then 10 N over
        ControlCycle cycle(q0, permissiveBounds());
        cycle.setTaskFrame(R_tool(q0));
        cycle.setReflexGains(0.01, 1.0);          // 0.01 * 10 N is five times the limit

        CycleResult r;
        for (int k = 0; k < 1000; ++k) {
            r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -f_pinned), kDt);
        }
        const double limit = (f_pinned < a.f_des) ? kReflexMax : -kReflexMax;
        EXPECT_NEAR(r.vz, limit, kVzTol) << "pinned at " << f_pinned;

        // Error gone: with no stored integral the output is zero at once.
        r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -a.f_des), kDt);
        EXPECT_NEAR(r.vz, 0.0, kVzTol) << "pinned at " << f_pinned;
    }
}

// ---- Bad inputs ----

// A NaN force stops the axis and keeps the contact state. See test_control_cycle.md #23.
// The bad value is placed in each of the three components in turn: a bad
// component the projection weights by zero must still be caught (inf * 0 = NaN).
TEST(ControlCycle, NonFiniteForceStopsTheAxisAndKeepsTheContactState) {
    const auto q0 = bentConfig();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = 5.0;

    for (const double bad : {nan, inf, -inf}) {
        for (int c = 0; c < 3; ++c) {
            Eigen::Vector3d f = kNoForce;
            f(c) = bad;
            const CycleResult r = cycle.step(q0, a, f, kDt);
            ASSERT_TRUE(r.ik_ok);
            EXPECT_EQ(r.vz, 0.0) << "component " << c;
            EXPECT_FALSE(r.in_contact) << "component " << c;
            EXPECT_FALSE(std::isfinite(r.f_n)) << "component " << c;
            EXPECT_TRUE(sameTarget(r, q0)) << "component " << c;
        }
    }

    const Eigen::Vector3d press3(0.0, 0.0, -3.0);
    CycleResult r = cycle.step(q0, a, press3, kDt);
    ASSERT_TRUE(r.in_contact);
    const auto before = r.q_send;

    for (const double bad : {nan, inf, -inf}) {
        for (int c = 0; c < 3; ++c) {
            Eigen::Vector3d f = press3;
            f(c) = bad;
            r = cycle.step(q0, a, f, kDt);
            EXPECT_EQ(r.vz, 0.0) << "component " << c;
            EXPECT_TRUE(r.in_contact) << "component " << c;
            EXPECT_TRUE(sameTarget(r, before)) << "component " << c;
        }
    }

    // The next good sample picks up where the last good one left off.
    r = cycle.step(q0, a, press3, kDt);
    EXPECT_NEAR(r.vz, kKp * 2.0, kVzTol);
}

// A NaN force command is counted and treated as zero. See test_control_cycle.md #24.
TEST(ControlCycle, NonFiniteForceCommandIsCountedAndTreatedAsZero) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(R_tool(q0));
    cycle.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = std::numeric_limits<double>::quiet_NaN();

    CycleResult r = cycle.step(q0, a, kNoForce, kDt);
    ASSERT_TRUE(r.ik_ok);
    EXPECT_EQ(r.vz, 0.0);
    EXPECT_TRUE(sameTarget(r, q0));
    EXPECT_EQ(cycle.interventions().non_finite_rejected, 1u);

    r = cycle.step(q0, a, Eigen::Vector3d(0.0, 0.0, -4.0), kDt);
    EXPECT_NEAR(r.vz, -kKp * 4.0, kVzTol);
    EXPECT_EQ(cycle.interventions().non_finite_rejected, 2u);
}

// ==== The force projection itself ====

// Pressing the tool toward the flange reads negative tool z (verified on the
// sensor, 16 Oct 2026). With the task frame latched tool-down, step() must call
// that pressing: f_n > 0. Pulling must read negative and never turn contact on.
// See test_control_cycle.md #25.
TEST(ControlCycle, PressAlongToolAxisReadsAsPositiveNormalForce) {
    const auto q0 = kinova_lowlevel::toolDownStartPoseRad();

    Action a;
    a.f_des = 8.0;

    ControlCycle pressing(q0, permissiveBounds());
    pressing.setTaskFrame(R_tool(q0));
    pressing.setReflexGains(kKp, 0.0);

    CycleResult r = pressing.step(q0, a, Eigen::Vector3d(0.0, 0.0, -5.0), kDt);
    ASSERT_TRUE(r.ik_ok);
    EXPECT_NEAR(r.f_n, 5.0, kFnTol);
    EXPECT_TRUE(r.in_contact);
    EXPECT_NEAR(r.vz, kKp * 3.0, kVzTol);

    ControlCycle pulling(q0, permissiveBounds());
    pulling.setTaskFrame(R_tool(q0));
    pulling.setApproachSpeed(kApproach);

    r = pulling.step(q0, a, Eigen::Vector3d(0.0, 0.0, 5.0), kDt);
    ASSERT_TRUE(r.ik_ok);
    EXPECT_NEAR(r.f_n, -5.0, kFnTol);
    EXPECT_FALSE(r.in_contact);
    EXPECT_NEAR(r.vz, kApproach, kVzTol);
}

// Force across the normal does not change f_n or the reflex output.
// See test_control_cycle.md #26.
TEST(ControlCycle, SidewaysForceDoesNotChangeTheNormalForce) {
    const auto q0 = bentConfig();

    ControlCycle pure(q0, permissiveBounds());
    ControlCycle sideways(q0, permissiveBounds());
    pure.setTaskFrame(R_tool(q0));
    sideways.setTaskFrame(R_tool(q0));
    pure.setReflexGains(kKp, 0.0);
    sideways.setReflexGains(kKp, 0.0);

    Action a;
    a.f_des = 5.0;

    // Same 3 N press; the second one also carries 2 N and 1 N across the tool axis.
    const CycleResult rp = pure.step(q0, a, Eigen::Vector3d(0.0, 0.0, -3.0), kDt);
    const CycleResult rs = sideways.step(q0, a, Eigen::Vector3d(2.0, 1.0, -3.0), kDt);

    ASSERT_TRUE(rs.ik_ok);
    EXPECT_NEAR(rs.f_n, 3.0, kFnTol);
    EXPECT_TRUE(rs.in_contact);
    EXPECT_NEAR(rs.vz, rp.vz, kVzTol);
}

// ==== Frames ====

// The workspace box judges motion in the base frame, whatever the task frame.
// With task z pointing down, the approach (task +z) moves the tool DOWN in base.
// Below the floor that must be refused; above the ceiling it is a move back
// inside and must pass. See test_control_cycle.md #27.
TEST(ControlCycle, WorkspaceBoxJudgesMotionInTheBaseFrame) {
    const auto q0 = bentConfig();

    Action a;
    a.f_des = 5.0;   // no contact, so the switch chooses the approach speed

    {
        SafetyBounds bounds = permissiveBounds();
        bounds.ws_z_min = 100.0;   // the tool is below the floor by construction
        ControlCycle cycle(q0, bounds);
        cycle.setTaskFrame(taskZDown());
        cycle.setApproachSpeed(kApproach);

        const CycleResult r = cycle.step(q0, a, kNoForce, kDt);
        ASSERT_TRUE(r.ik_ok);
        EXPECT_NEAR(r.vz, kApproach, kVzTol) << "the switch asked to approach";
        EXPECT_TRUE(sameTarget(r, q0)) << "a move further below the floor was let through";
        EXPECT_EQ(cycle.interventions().workspace_refused, 1u);
    }
    {
        SafetyBounds bounds = permissiveBounds();
        bounds.ws_z_max = -100.0;  // the tool is above the ceiling by construction
        ControlCycle cycle(q0, bounds);
        cycle.setTaskFrame(taskZDown());
        cycle.setApproachSpeed(kApproach);

        const CycleResult r = cycle.step(q0, a, kNoForce, kDt);
        ASSERT_TRUE(r.ik_ok);
        EXPECT_FALSE(sameTarget(r, q0)) << "a move back inside the box was refused";
        EXPECT_EQ(cycle.interventions().workspace_refused, 0u);
    }
}

// measuredNormalForce() and step() report the same f_n for the same inputs:
// one projection, one sign. See test_control_cycle.md #28.
TEST(ControlCycle, PreLoopForceCheckMatchesTheLoop) {
    const auto q0 = bentConfig();
    ControlCycle cycle(q0, permissiveBounds());
    cycle.setTaskFrame(taskZDown());   // a frame unrelated to the tool's rotation

    const Eigen::Vector3d f_tool(1.5, -2.0, -4.0);
    const double before = cycle.measuredNormalForce(q0, f_tool);
    const CycleResult r = cycle.step(q0, Action{}, f_tool, kDt);

    EXPECT_EQ(before, r.f_n);
    EXPECT_TRUE(std::isfinite(before));
    EXPECT_FALSE(std::isfinite(cycle.measuredNormalForce(
        q0, Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0))));
}

// ==== The scripted surface task ====

// Before contact: press, never slide, never unload — however long it takes.
// See test_control_cycle.md #29.
TEST(SurfaceTaskSource, NothingHappensBeforeContact) {
    const kinova_lowlevel::SurfaceTaskProfile p;
    const kinova_lowlevel::SurfaceTaskSource wipe(p, true);

    for (const double t : {0.0, 10.0, 59.9, 1000.0}) {
        EXPECT_EQ(wipe.at(t).f_des, p.f_des_n) << "t " << t;
        EXPECT_EQ(wipe.at(t).vx, 0.0) << "t " << t;
    }
}

// After contact at a late time: settle, three full out-and-back strokes, hold,
// unload — all timed from contact. Hold mode never moves sideways. Only the
// first contact report counts. See test_control_cycle.md #30.
TEST(SurfaceTaskSource, PhasesAreTimedFromFirstContact) {
    const kinova_lowlevel::SurfaceTaskProfile p;
    const double t_contact = 17.3;   // [s] a late, uneven contact time

    kinova_lowlevel::SurfaceTaskSource hold(p, false);
    kinova_lowlevel::SurfaceTaskSource wipe(p, true);
    hold.onContact(t_contact);
    wipe.onContact(t_contact);
    wipe.onContact(t_contact + 5.0);   // a later report must not move the clock

    EXPECT_DOUBLE_EQ(wipe.wipeStart(), t_contact + p.settle_s);

    double x_hold = 0.0, x_wipe = 0.0, x_wipe_max = 0.0, x_wipe_min = 0.0;
    double x_at_wipe_start = -1.0;
    const int n = static_cast<int>(80.0 / kDt);
    for (int k = 0; k < n; ++k) {
        const double t = k * kDt;
        if (x_at_wipe_start < 0.0 && t >= wipe.wipeStart()) x_at_wipe_start = x_wipe;
        x_hold += hold.at(t).vx * kDt;
        x_wipe += wipe.at(t).vx * kDt;
        x_wipe_max = std::max(x_wipe_max, x_wipe);
        x_wipe_min = std::min(x_wipe_min, x_wipe);
    }

    EXPECT_EQ(x_hold, 0.0);
    EXPECT_EQ(x_at_wipe_start, 0.0) << "the tool slid before the wipe window";
    // Riemann sum of A sin over whole periods: error O(A * dt) = ~5e-6 m.
    EXPECT_NEAR(x_wipe, 0.0, 1e-5) << "the tool does not end where it started";
    EXPECT_NEAR(x_wipe_max, p.stroke_m, 1e-5);
    EXPECT_GE(x_wipe_min, -1e-5) << "the stroke must be one-signed, +x only";

    for (const auto* src : {&hold, &wipe}) {
        EXPECT_EQ(src->at(wipe.unloadStart() - 1e-3).f_des, p.f_des_n);
        EXPECT_EQ(src->at(wipe.unloadStart()).f_des, 0.0);
        EXPECT_EQ(src->at(wipe.unloadStart()).vx, 0.0);
    }
}
