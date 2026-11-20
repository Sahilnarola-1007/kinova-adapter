// =============================================================================
// test_force_mailbox — ForceMailbox: one writer thread, one reader thread.
// =============================================================================
// Plain-language explanation: test_force_mailbox.md, next to this file.
// Run under ThreadSanitizer in a separate tree (-DENABLE_TSAN=ON) as well as
// in the normal build.
// =============================================================================

#include "kinova_lowlevel/ForceGate.hpp"
#include "kinova_lowlevel/ForceMailbox.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

namespace kl = kinova_lowlevel;

namespace {

// Clean reads the reader must collect before the writer is told to stop.
constexpr uint64_t kTargetGoodReads = 200'000;

// Upper bound on the stress test, so a broken mailbox fails instead of hanging.
// Under ThreadSanitizer the target is reached in well under this.
constexpr auto kStressTimeLimit = std::chrono::seconds(10);

// Varying pause between writes, in spin iterations. Back-to-back writes leave
// no gap for any read to complete; the real writer runs at ~1 kHz. A varying
// gap gives both reads that overlap a write and reads that do not.
constexpr uint32_t kMaxSpin = 256;

}  // namespace

// Negative: a fresh mailbox has nothing to hand out.
TEST(ForceMailbox, ReadBeforeAnyWriteFails) {
    kl::ForceMailbox mb;
    kl::ForceSample out;
    out.fx = 42.0;
    out.tz = 43.0;
    EXPECT_FALSE(mb.read(out));
    EXPECT_EQ(out.fx, 42.0);   // untouched on failure
    EXPECT_EQ(out.tz, 43.0);
}

TEST(ForceMailbox, ReadReturnsLastWriteExactly) {
    kl::ForceMailbox mb;
    // Six distinct values, so a torque landing in a force field, or two torque
    // fields swapped, shows up.
    mb.write(1.5, -2.25, -3.2, 0.125, -0.0625, 0.03125, 123456789);

    kl::ForceSample out;
    ASSERT_TRUE(mb.read(out));
    // Exact equality: values are copied, never computed, so no tolerance.
    EXPECT_EQ(out.fx, 1.5);
    EXPECT_EQ(out.fy, -2.25);
    EXPECT_EQ(out.fz, -3.2);
    EXPECT_EQ(out.tx, 0.125);
    EXPECT_EQ(out.ty, -0.0625);
    EXPECT_EQ(out.tz, 0.03125);
    EXPECT_EQ(out.t_rx_ns, 123456789);
    EXPECT_EQ(out.count, 1u);
}

TEST(ForceMailbox, NewerWriteReplacesOlder) {
    kl::ForceMailbox mb;
    mb.write(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1);
    mb.write(2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2);

    kl::ForceSample out;
    ASSERT_TRUE(mb.read(out));
    EXPECT_EQ(out.fz, 2.0);
    EXPECT_EQ(out.tz, 2.0);
    EXPECT_EQ(out.t_rx_ns, 2);
    EXPECT_EQ(out.count, 2u);
}

// Repeated reads with no new write return the same sample and the same count,
// which is how the loop tells "no new sample" apart from "new sample".
TEST(ForceMailbox, RepeatedReadWithoutWriteRepeatsCount) {
    kl::ForceMailbox mb;
    mb.write(0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 7);

    kl::ForceSample a, b;
    ASSERT_TRUE(mb.read(a));
    ASSERT_TRUE(mb.read(b));
    EXPECT_EQ(a.count, b.count);
    EXPECT_EQ(a.fz, b.fz);
}

// Write k puts the value k in all six force and torque fields and k as the
// timestamp. A torn read mixes two writes, so its fields disagree with each
// other or with the count.
TEST(ForceMailbox, ConcurrentReadsAreNeverTorn) {
    kl::ForceMailbox mb;
    std::atomic<bool> reader_done{false};
    std::atomic<uint64_t> last_written{0};

    std::thread writer([&]() {
        std::atomic<uint32_t> spin_sink{0};
        uint64_t k = 0;
        while (!reader_done.load()) {
            ++k;
            const double v = static_cast<double>(k);
            mb.write(v, v, v, v, v, v, static_cast<int64_t>(k));
            const uint32_t spins = static_cast<uint32_t>(k % kMaxSpin);
            for (uint32_t i = 0; i < spins; ++i) {
                spin_sink.fetch_add(1, std::memory_order_relaxed);
            }
        }
        last_written.store(k);
    });

    const auto deadline = std::chrono::steady_clock::now() + kStressTimeLimit;
    uint64_t good_reads = 0, rejected_reads = 0, torn_reads = 0, count_went_back = 0;
    uint64_t last_count = 0;
    kl::ForceSample out;
    while (good_reads < kTargetGoodReads &&
           std::chrono::steady_clock::now() < deadline) {
        if (!mb.read(out)) { ++rejected_reads; continue; }
        ++good_reads;
        const double k = static_cast<double>(out.count);
        if (out.fx != k || out.fy != k || out.fz != k ||
            out.tx != k || out.ty != k || out.tz != k ||
            out.t_rx_ns != static_cast<int64_t>(out.count)) {
            ++torn_reads;
        }
        if (out.count < last_count) ++count_went_back;
        last_count = out.count;
    }
    reader_done.store(true);
    writer.join();

    EXPECT_EQ(torn_reads, 0u);
    EXPECT_EQ(count_went_back, 0u);
    EXPECT_EQ(good_reads, kTargetGoodReads)
        << "reader collected only " << good_reads << " clean reads in the time limit ("
        << rejected_reads << " rejected)";

    // Once the writer has stopped, the reader always sees the final write.
    ASSERT_TRUE(mb.read(out));
    EXPECT_EQ(out.count, last_written.load());
    EXPECT_EQ(out.fz, static_cast<double>(last_written.load()));
    EXPECT_EQ(out.tz, static_cast<double>(last_written.load()));

    // Informational: how often the reader overlapped a write and rejected it.
    RecordProperty("good_reads", static_cast<int>(good_reads));
    RecordProperty("rejected_reads", static_cast<int>(rejected_reads));
}

// =============================================================================
// ForceGate — is a sample fresh enough to drive the reflex?
// =============================================================================

namespace {
constexpr int64_t kMaxAgeNs = 20'000'000;   // [ns] the value step1_loop uses
constexpr int64_t kNowNs    = 5'000'000'000;
}  // namespace

TEST(ForceGate, FreshSampleIsUsedUpToAndIncludingTheLimit) {
    EXPECT_TRUE(kl::forceSampleUsable(true, kNowNs, kNowNs, kMaxAgeNs));
    EXPECT_TRUE(kl::forceSampleUsable(true, kNowNs - 2'000'000, kNowNs, kMaxAgeNs));
    EXPECT_TRUE(kl::forceSampleUsable(true, kNowNs - kMaxAgeNs, kNowNs, kMaxAgeNs));
}

// Negative: a frozen stream, no stream yet, and a timestamp from another clock.
TEST(ForceGate, StaleMissingOrFutureSampleIsRejected) {
    EXPECT_FALSE(kl::forceSampleUsable(true, kNowNs - kMaxAgeNs - 1, kNowNs, kMaxAgeNs));
    EXPECT_FALSE(kl::forceSampleUsable(true, kNowNs - 10 * kMaxAgeNs, kNowNs, kMaxAgeNs));
    EXPECT_FALSE(kl::forceSampleUsable(false, kNowNs, kNowNs, kMaxAgeNs));
    EXPECT_FALSE(kl::forceSampleUsable(true, kNowNs + 1, kNowNs, kMaxAgeNs));
}
