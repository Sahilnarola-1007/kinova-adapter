/**
 * @file test_contact_mock.cpp
 * @brief Closed-loop contact tests: ControlCycle + mock servo + spring surface.
 *
 * What each test checks, why and how: tests/test_contact_mock.md.
 */

#include <gtest/gtest.h>

#include "kinova_lowlevel/ControlCycle.hpp"
#include "kinova_lowlevel/MockSurface.hpp"
#include "kinova_wrapper/kortex_mock.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using kinova_lowlevel::Action;
using kinova_lowlevel::ControlCycle;
using kinova_lowlevel::CycleResult;
using kinova_lowlevel::kNumJoints;
using kinova_lowlevel::kToolDownStartPoseDeg;
using kinova_lowlevel::MockSurface;
using kinova_lowlevel::toolDownStartPoseRad;

constexpr double kDt       = 0.001;              // [s] one loop period at 1 kHz
constexpr double kRadToDeg = 57.29577951308232;
constexpr double kTool     = 0.113;              // [m] flange-to-tip, same as the loop

// Set explicitly so these tests do not depend on ControlCycle's default, which
// is tuned for hardware. 0.02 m/s keeps each run a few seconds of simulated time.
constexpr double kApproach = 0.02;               // [m/s] along task +z

// Copies of the two angle conversions in step1_loop.cpp.
double toSignedDeg(double a) {
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return (w > 180.0) ? w - 360.0 : w;
}

double wrapDeg360(double a) {
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return w;
}

double wrapDiffDeg(double d) {
    d = std::fmod(d + 180.0, 360.0);
    if (d <= 0.0) d += 360.0;
    return d - 180.0;
}

/// What one closed-loop run looked like.
struct ContactRun {
    int    first_contact_cycle = -1;    // -1 = never touched
    int    contact_losses      = 0;     // times contact was lost after the first touch
    int    hold_cycles         = 0;     // cycles with no valid joint target
    double peak_force          = 0.0;   // [N]
    double final_force         = 0.0;   // [N] mean over the last 0.5 s
    double final_ripple        = 0.0;   // [N] max minus min over the last 0.5 s
    double max_gap_deg         = 0.0;   // [deg] largest command-to-actual joint gap
    double min_w               = 1e9;   // smallest manipulability seen
    double start_tip_z         = 0.0;   // [m]
    double surface_z           = 0.0;   // [m]
    std::vector<double> force;          // [N] per cycle
};

/// Run the 1 kHz chain against the mock servo and a spring surface.
/// Same order of work per cycle as step1_loop.cpp.
ContactRun runContact(double stiffness, double f_des, int cycles, double gap_m = 0.030) {
    k_api::mock_control::ScopedReset guard;
    k_api::mock_control::set_fixed_dt(kDt);
    k_api::mock_control::set_feedback_pre_step(true);
    k_api::mock_control::set_enforce_joint_limits(false);
    k_api::mock_control::set_wrap_positions(true);
    k_api::mock_control::set_check_command_id(true);

    for (uint32_t i = 0; i < kNumJoints; ++i) {
        k_api::mock_control::seed_position(i, kToolDownStartPoseDeg[i]);
    }

    k_api::TransportClientUdp          transport;
    k_api::RouterClient                router(&transport);
    k_api::BaseCyclic::BaseCyclicClient base_cyclic(&router);

    // Seed the command and the integrator from the measured start, as the loop does.
    const auto feedback_init = base_cyclic.RefreshFeedback();
    std::array<double, kNumJoints> q0_rad{};
    std::array<double, kNumJoints> q_send_deg{};
    k_api::BaseCyclic::Command command;
    command.set_frame_id(0);
    for (uint32_t i = 0; i < kNumJoints; ++i) {
        const double q_deg = feedback_init.actuators(static_cast<int>(i)).position();
        q_send_deg[i] = toSignedDeg(q_deg);
        q0_rad[i]     = q_send_deg[i] / kRadToDeg;
        command.add_actuators();
        command.mutable_actuators(static_cast<int>(i))->set_command_id(0);
        command.mutable_actuators(static_cast<int>(i))->set_position(q_deg);
    }

    const KinovaKinematics kin(kTool);
    const Eigen::Matrix4d  T_start = kin.computeFK(q0_rad);

    ContactRun run;
    run.start_tip_z = kin.getPosition(T_start).z();
    run.surface_z   = run.start_tip_z - gap_m;
    run.force.reserve(static_cast<std::size_t>(cycles));

    const MockSurface surface(run.surface_z, stiffness, kTool);

    // Task frame set once at the start: z is the tool axis, pointing into the surface.
    ControlCycle cycle(q0_rad, SafetyBounds{});
    cycle.setTaskFrame(kin.getRotation(T_start));
    cycle.setApproachSpeed(kApproach);

    Action action;
    action.f_des = f_des;

    bool was_in_contact = false;
    std::array<double, kNumJoints> q_meas_rad{};
    std::array<double, kNumJoints> q_meas_deg{};
    std::array<double, kNumJoints> q_true_rad{};

    for (int k = 0; k < cycles; ++k) {
        // 1. Send last cycle's command, receive feedback.
        const auto feedback = base_cyclic.Refresh(command);

        // 2. Measured joints: wrapped degrees -> signed degrees -> radians.
        for (uint32_t i = 0; i < kNumJoints; ++i) {
            q_meas_deg[i] = toSignedDeg(feedback.actuators(static_cast<int>(i)).position());
            q_meas_rad[i] = q_meas_deg[i] / kRadToDeg;
        }

        // 3. Force from where the arm really is right now: F = k * depth.
        //    f_n is the surface's own magnitude, kept for the assertions.
        //    f_tool is what the wrist sensor would report: the same force in the
        //    TRUE tool frame, raw sensor sign. Only f_tool goes into the chain.
        for (uint32_t i = 0; i < kNumJoints; ++i) {
            q_true_rad[i] = k_api::mock_control::true_position(i) / kRadToDeg;
        }
        const double          f_n    = surface.force(q_true_rad);
        const Eigen::Vector3d f_tool = surface.forceTool(q_true_rad);

        // 4. The chain, 13 steps.
        const CycleResult r = cycle.step(q_meas_rad, action, f_tool, kDt);

        // 5. Hold on a failed solve, otherwise take the new target.
        if (!r.ik_ok || std::isnan(r.w)) {
            ++run.hold_cycles;
        } else {
            for (uint32_t i = 0; i < kNumJoints; ++i) {
                q_send_deg[i] = r.q_send[i] * kRadToDeg;
            }
            run.min_w = std::min(run.min_w, r.w);
        }

        // 6. Gap between command and arm, on the circle.
        for (uint32_t i = 0; i < kNumJoints; ++i) {
            run.max_gap_deg = std::max(
                run.max_gap_deg, std::fabs(wrapDiffDeg(q_send_deg[i] - q_meas_deg[i])));
        }

        // 7. Stage the command for the next Refresh.
        command.set_frame_id(static_cast<uint32_t>(k + 1));
        for (uint32_t i = 0; i < kNumJoints; ++i) {
            auto* a = command.mutable_actuators(static_cast<int>(i));
            a->set_position(wrapDeg360(q_send_deg[i]));
            a->set_command_id(a->command_id() + 1);
        }

        // 8. Record.
        run.force.push_back(f_n);
        run.peak_force = std::max(run.peak_force, f_n);
        if (r.in_contact && run.first_contact_cycle < 0) run.first_contact_cycle = k;
        if (was_in_contact && !r.in_contact) ++run.contact_losses;
        was_in_contact = r.in_contact;
    }

    const std::size_t tail = std::min<std::size_t>(500, run.force.size());
    if (tail > 0) {
        double sum = 0.0, lo = 1e300, hi = -1e300;
        for (std::size_t i = run.force.size() - tail; i < run.force.size(); ++i) {
            sum += run.force[i];
            lo = std::min(lo, run.force[i]);
            hi = std::max(hi, run.force[i]);
        }
        run.final_force  = sum / static_cast<double>(tail);
        run.final_ripple = hi - lo;
    }
    return run;
}

}  // namespace

// -----------------------------------------------------------------------------
// The surface
// -----------------------------------------------------------------------------

// No force while the tip is above the surface, and never a pulling force. See test_contact_mock.md #1.
TEST(MockSurface, NoForceAboveTheSurfaceAndNeverPulls) {
    const KinovaKinematics kin(kTool);
    const auto   q     = toolDownStartPoseRad();
    const double tip_z = kin.getPosition(kin.computeFK(q)).z();

    for (const double gap : {0.5, 0.03, 0.001, 1e-6}) {
        const MockSurface surface(tip_z - gap, 1.0e5, kTool);
        EXPECT_EQ(surface.force(q), 0.0) << "gap " << gap;
        EXPECT_LT(surface.depth(q), 0.0) << "gap " << gap;
    }
}

// Below the surface the force is stiffness times depth. See test_contact_mock.md #2.
TEST(MockSurface, ForceIsStiffnessTimesDepth) {
    const KinovaKinematics kin(kTool);
    const auto   q     = toolDownStartPoseRad();
    const double tip_z = kin.getPosition(kin.computeFK(q)).z();

    for (const double k : {1.0e3, 1.0e4, 1.0e5}) {
        for (const double depth : {0.0005, 0.001, 0.002}) {
            const MockSurface surface(tip_z + depth, k, kTool);
            EXPECT_NEAR(surface.depth(q), depth, 1e-12);
            EXPECT_NEAR(surface.force(q), k * depth, k * 1e-12);
        }
    }
}

// With the tool pointing down, the sensor reading is the force on negative tool z. See test_contact_mock.md #2b.
TEST(MockSurface, SensorReadingIsNegativeToolZWhenToolPointsDown) {
    const KinovaKinematics kin(kTool);
    const auto   q     = toolDownStartPoseRad();
    const double tip_z = kin.getPosition(kin.computeFK(q)).z();

    const MockSurface surface(tip_z + 0.001, 5.0e3, kTool);   // 1 mm deep -> 5 N
    const Eigen::Vector3d f = surface.forceTool(q);

    EXPECT_NEAR(f.z(), -surface.force(q), 1e-9);
    EXPECT_NEAR(f.x(), 0.0, 1e-9);
    EXPECT_NEAR(f.y(), 0.0, 1e-9);
    EXPECT_NEAR(f.norm(), surface.force(q), 1e-12);
}

// -----------------------------------------------------------------------------
// The start pose
// -----------------------------------------------------------------------------

// The tool points straight down at the start pose. See test_contact_mock.md #3.
TEST(StartPose, ToolPointsStraightDown) {
    const KinovaKinematics kin(kTool);
    const Eigen::Matrix3d  R = kin.getRotation(kin.computeFK(toolDownStartPoseRad()));

    EXPECT_NEAR(R(0, 2), 0.0, 1e-9);
    EXPECT_NEAR(R(1, 2), 0.0, 1e-9);
    EXPECT_NEAR(R(2, 2), -1.0, 1e-9);
}

// The start pose is not singular, inside the joint limits and inside the workspace box. See test_contact_mock.md #4.
TEST(StartPose, IsWellConditionedAndInsideEveryLimit) {
    const KinovaKinematics kin(kTool);
    const SafetyBounds     bounds;
    const auto             q = toolDownStartPoseRad();

    EXPECT_GT(kin.manipulability(kin.computeJacobian(q)), 0.05);

    constexpr double kMarginRad = 0.5;   // about 29 degrees
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        EXPECT_GT(q[j], bounds.joint_pos_min[j] + kMarginRad) << "joint " << j;
        EXPECT_LT(q[j], bounds.joint_pos_max[j] - kMarginRad) << "joint " << j;
    }

    const Eigen::Vector3d p = kin.getPosition(kin.computeFK(q));
    constexpr double kMarginM = 0.10;
    EXPECT_GT(p.x(), bounds.ws_x_min + kMarginM);
    EXPECT_LT(p.x(), bounds.ws_x_max - kMarginM);
    EXPECT_GT(p.y(), bounds.ws_y_min + kMarginM);
    EXPECT_LT(p.y(), bounds.ws_y_max - kMarginM);
    EXPECT_GT(p.z(), bounds.ws_z_min + kMarginM);
    EXPECT_LT(p.z(), bounds.ws_z_max - kMarginM);
}

// -----------------------------------------------------------------------------
// The closed loop
// -----------------------------------------------------------------------------

// With no force asked for, the arm stays at the start pose and never touches. See test_contact_mock.md #5.
TEST(ContactMock, ZeroForceCommandStaysAtTheStartPose) {
    const ContactRun run = runContact(1.0e4, 0.0, 2000);

    EXPECT_EQ(run.first_contact_cycle, -1);
    EXPECT_EQ(run.peak_force, 0.0);
    EXPECT_EQ(run.hold_cycles, 0);
    EXPECT_LT(run.max_gap_deg, 1e-9);
}

// The tool comes down at the approach speed and touches when expected. See test_contact_mock.md #6.
TEST(ContactMock, ApproachReachesTheSurfaceOnTime) {
    const double gap = 0.030;                         // [m]
    const ContactRun run = runContact(1.0e4, 5.0, 3000, gap);

    const int expected = static_cast<int>(gap / kApproach / kDt);   // 1500 cycles at 0.02 m/s
    ASSERT_GE(run.first_contact_cycle, 0) << "the tool never touched the surface";
    EXPECT_GT(run.first_contact_cycle, expected);
    EXPECT_LT(run.first_contact_cycle, expected + 100);
    EXPECT_EQ(run.hold_cycles, 0);
}

// On a soft surface the force settles at the commanded value and stays there. See test_contact_mock.md #7.
TEST(ContactMock, SettlesAtTheCommandedForceOnASoftSurface) {
    const double f_des = 5.0;
    const ContactRun run = runContact(5.0e3, f_des, 8000);

    ASSERT_GE(run.first_contact_cycle, 0);
    EXPECT_EQ(run.contact_losses, 0);
    EXPECT_EQ(run.hold_cycles, 0);
    EXPECT_NEAR(run.final_force, f_des, 0.05);
    EXPECT_LT(run.final_ripple, 0.02);
    EXPECT_LT(run.peak_force, f_des + 0.5);
    EXPECT_LT(run.max_gap_deg, 1.5);
    EXPECT_GT(run.min_w, 0.05);
}
