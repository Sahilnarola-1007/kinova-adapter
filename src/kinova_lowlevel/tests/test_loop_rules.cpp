// =============================================================================
// test_loop_rules — the per-cycle action rules every ControlCycle runner shares.
// =============================================================================
// Plain-language explanation: test_loop_rules.md, next to this file.
// Pure functions, no SDK, no mock: runs in both the mock and hardware trees.
// =============================================================================

#include "kinova_lowlevel/LoopConstants.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace kl = kinova_lowlevel;

namespace {

// Every channel non-zero and distinct, so a field that is wrongly zeroed or
// swapped shows up.
kl::Action fullAction() {
    kl::Action a;
    a.f_des = 5.0;
    a.vx = 0.01;
    a.vy = -0.02;
    a.wx = 0.1;
    a.wy = -0.2;
    a.wz = 0.3;
    return a;
}

}  // namespace

// ─── gateTangentialChannels ──────────────────────────────────────────────────

TEST(GateTangentialChannels, NotInContactZeroesTangentialAndKeepsForce)
{
    kl::Action a = fullAction();
    kl::gateTangentialChannels(a, false);

    EXPECT_EQ(a.vx, 0.0);
    EXPECT_EQ(a.vy, 0.0);
    EXPECT_EQ(a.wx, 0.0);
    EXPECT_EQ(a.wy, 0.0);
    EXPECT_EQ(a.wz, 0.0);
    EXPECT_EQ(a.f_des, 5.0) << "the force channel must reach the reflex untouched";
}

TEST(GateTangentialChannels, InContactChangesNothing)
{
    const kl::Action in = fullAction();
    kl::Action a = in;
    kl::gateTangentialChannels(a, true);

    EXPECT_EQ(a.f_des, in.f_des);
    EXPECT_EQ(a.vx, in.vx);
    EXPECT_EQ(a.vy, in.vy);
    EXPECT_EQ(a.wx, in.wx);
    EXPECT_EQ(a.wy, in.wy);
    EXPECT_EQ(a.wz, in.wz);
}

// ─── overloadTripped ─────────────────────────────────────────────────────────

TEST(OverloadTripped, FalseBelowTheBound)
{
    EXPECT_FALSE(kl::overloadTripped(kl::kForceOverloadN - 1.0));
}

TEST(OverloadTripped, FalseExactlyAtTheBoundTrueJustAbove)
{
    // The next representable double above the bound: proves the comparison is
    // strict without picking an arbitrary margin.
    const double just_above =
        std::nextafter(kl::kForceOverloadN, std::numeric_limits<double>::infinity());

    EXPECT_FALSE(kl::overloadTripped(kl::kForceOverloadN));
    EXPECT_TRUE(kl::overloadTripped(just_above));
}

TEST(OverloadTripped, FalseForNaN)
{
    EXPECT_FALSE(kl::overloadTripped(std::numeric_limits<double>::quiet_NaN()));
}

TEST(OverloadTripped, FalseForPositiveInfinity)
{
    // The one non-finite input a bare comparison would let through.
    EXPECT_FALSE(kl::overloadTripped(std::numeric_limits<double>::infinity()));
}
