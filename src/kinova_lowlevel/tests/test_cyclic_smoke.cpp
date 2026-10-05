// =============================================================================
// Transport smoke test.
//
// Commands every joint to stay exactly where it already is, runs 100 cycles,
// and asserts nothing moved. It tests the PLUMBING — refresh feedback, enter
// low-level servoing, send a command, receive feedback — with no control math
// in the path. If a joint drifts here, the transport layer is wrong, not the
// controller.
// =============================================================================

#include <gtest/gtest.h>
#include "kinova_wrapper/kortex_mock.hpp"

namespace kc = k_api;

TEST(CyclicSmoke, HoldPositionDoesNotMove) {
    kc::mock_control::ScopedReset guard;      // singleton isolation
    kc::mock_control::set_fixed_dt(0.001);    // deterministic 1 ms step

    kc::mock_control::seed_position(1, 10.0);
    kc::mock_control::seed_position(3, -20.0);

    kc::TransportClientUdp udp;
    udp.connect("192.168.1.10", 10001);
    kc::RouterClient router(&udp, [](kc::KError) {});
    kc::BaseCyclic::BaseCyclicClient cyclic(&router);
    kc::Base::BaseClient base(&router);

    // 1. seed the command from current state
    const auto fb0 = cyclic.RefreshFeedback();
    ASSERT_EQ(fb0.actuators_size(), 7);

    kc::BaseCyclic::Command cmd;
    cmd.set_frame_id(0);
    for (int i = 0; i < 7; ++i) {
        cmd.add_actuators();
        cmd.mutable_actuators(i)->set_command_id(0);
        cmd.mutable_actuators(i)->set_position(fb0.actuators(i).position());
    }

    // 2. enter low-level servoing
    kc::Base::ServoingModeInformation mode;
    mode.set_servoing_mode(kc::Base::ServoingMode::LOW_LEVEL_SERVOING);
    base.SetServoingMode(mode);

    // 3. 100 cycles of hold-position
    for (int k = 1; k <= 100; ++k) {
        cmd.set_frame_id(static_cast<uint32_t>(k));
        for (int i = 0; i < 7; ++i) {
            auto* a = cmd.mutable_actuators(i);
            a->set_command_id(static_cast<uint32_t>(k));
        }
        cyclic.Refresh(cmd);
    }

    // 4. nothing moved
    for (uint32_t i = 0; i < 7; ++i) {
        EXPECT_NEAR(kc::mock_control::true_position(i),
                    fb0.actuators(static_cast<int>(i)).position(), 1e-9)
            << "joint " << i << " drifted during hold";
    }
}
