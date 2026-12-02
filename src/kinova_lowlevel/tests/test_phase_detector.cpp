// =============================================================================
// test_phase_detector — debounce, hysteresis and the task-frame freeze trigger
// =============================================================================
// Every expected cycle index below is derived from PhaseParams' defaults: a
// transition fires on the N-th consecutive cycle its condition holds, so a
// condition that starts holding at cycle k0 fires at k0 + N - 1.
// Plain words: test_phase_detector.md.
// =============================================================================

#include <gtest/gtest.h>

#include "kinova_lowlevel/PhaseDetector.hpp"

using kinova_lowlevel::Phase;
using kinova_lowlevel::PhaseDetector;
using kinova_lowlevel::PhaseParams;

namespace {

// One plug: 3 mm lead, 19 mm seat; every other field at its default
// (margin 2.0 mm, hyst 0.5 mm, seat_tol 1.0 mm, on 5, off 50, insert 10, seat 200).
PhaseParams fixtureParams()
{
    PhaseParams p{};
    p.lead_m = 0.003;
    p.seat_m = 0.019;
    return p;
}

// Depths [m] along TASK +z from the socket face, positive into the socket.
constexpr double kFreeDepthM    = -0.030;   // 30 mm above the face
constexpr double kFaceDepthM    = 0.000;    // touching the face
constexpr double kInsertDepthM  = 0.0055;   // past lead + margin = 5.0 mm
constexpr double kSeatDepthM    = 0.0185;   // past seat - tol = 18.0 mm
constexpr double kAboveExitM    = 0.0046;   // lead + 1.6 mm: between exit and entry lines
constexpr double kBelowExitM    = 0.0044;   // lead + 1.4 mm: below the exit line

constexpr int kSequenceEnd = 300;           // last cycle of the TEST 1 sequence

// TEST 1's input at cycle k: free, touching, inserted, seated.
struct Input { bool in_contact; double depth_m; };
Input sequenceInput(int k)
{
    if (k <= 9)  return {false, kFreeDepthM};
    if (k <= 29) return {true, kFaceDepthM};
    if (k <= 59) return {true, kInsertDepthM};
    return {true, kSeatDepthM};
}

Phase sequenceExpected(int k)
{
    if (k <= 13)  return Phase::APPROACH;
    if (k <= 38)  return Phase::CONTACT;
    if (k <= 258) return Phase::INSERT;
    return Phase::SEATED;
}

}  // namespace

// TEST 1: each transition on exactly the cycle its debounce count completes.
TEST(PhaseDetector, SequenceTransitionsOnExactCycles)
{
    PhaseDetector det(fixtureParams());
    for (int k = 0; k <= kSequenceEnd; ++k)
    {
        const Input in = sequenceInput(k);
        EXPECT_EQ(det.update(in.in_contact, in.depth_m), sequenceExpected(k)) << "k=" << k;
    }
    EXPECT_EQ(det.phase(), Phase::SEATED);
}

// TEST 2: a 4-cycle contact spike is rejected; 5 consecutive cycles are enough.
TEST(PhaseDetector, ContactSpikeRejectedAndThresholdExact)
{
    PhaseDetector det(fixtureParams());
    for (int k = 0; k <= 23; ++k)
    {
        const bool in_contact = (k <= 3);
        EXPECT_EQ(det.update(in_contact, kFaceDepthM), Phase::APPROACH) << "k=" << k;
    }
    for (int k = 24; k <= 27; ++k)
        EXPECT_EQ(det.update(true, kFaceDepthM), Phase::APPROACH) << "k=" << k;
    EXPECT_EQ(det.update(true, kFaceDepthM), Phase::CONTACT) << "k=28";
}

// TEST 3: INSERT holds between the exit and entry lines and leaves only below the
// exit line, after insert_cycles; that return to CONTACT is not a new touch.
TEST(PhaseDetector, InsertHysteresisAndNoFreezeOnReturnToContact)
{
    PhaseDetector det(fixtureParams());
    for (int k = 0; k <= 39; ++k)
    {
        const Input in = sequenceInput(k);
        det.update(in.in_contact, in.depth_m);
    }
    ASSERT_EQ(det.phase(), Phase::INSERT) << "k=39";

    for (int k = 40; k <= 139; ++k)
        EXPECT_EQ(det.update(true, kAboveExitM), Phase::INSERT) << "k=" << k;

    for (int k = 140; k <= 148; ++k)
        EXPECT_EQ(det.update(true, kBelowExitM), Phase::INSERT) << "k=" << k;
    EXPECT_EQ(det.update(true, kBelowExitM), Phase::CONTACT) << "k=149";
    EXPECT_FALSE(det.contactEnteredThisCycle()) << "k=149: INSERT -> CONTACT must not re-freeze";
}

// TEST 4: the frame-freeze trigger fires once, on the APPROACH -> CONTACT cycle.
TEST(PhaseDetector, ContactEnteredFiresOnlyOnEntryCycle)
{
    PhaseDetector det(fixtureParams());
    for (int k = 0; k <= kSequenceEnd; ++k)
    {
        const Input in = sequenceInput(k);
        det.update(in.in_contact, in.depth_m);
        EXPECT_EQ(det.contactEnteredThisCycle(), k == 14) << "k=" << k;
    }
}
