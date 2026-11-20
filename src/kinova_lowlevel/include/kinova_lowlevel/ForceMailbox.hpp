#pragma once

/**
 * @file ForceMailbox.hpp
 * @brief Lock-free hand-off of the newest force sample from one writer thread
 *        to one reader thread (a seqlock).
 *
 * Writer: the ROS subscription thread, once per /wrench_raw message.
 * Reader: the 1 kHz loop, once per cycle. The reader never blocks and never
 * waits on the writer, so a low-priority writer cannot delay the loop.
 *
 * Protocol: `seq_` is odd while a write is in progress and even when the
 * fields are complete. The reader copies the fields between two reads of
 * `seq_`; if the two differ, or the first is odd, the copy may mix two samples
 * and is rejected.
 *
 * Every field is a std::atomic accessed with release (writer) and acquire
 * (reader). That gives the ordering the protocol needs without standalone
 * fences, which ThreadSanitizer does not model.
 *
 * Exactly ONE writer thread is supported. Two writers would corrupt `seq_`.
 *
 * Values are stored as received: no sign flip, tare, or frame change happens
 * here. Force and torque come from the same message and share one timestamp,
 * so a complete read never pairs a force with another sample's torque.
 */

#include <atomic>
#include <cstdint>

namespace kinova_lowlevel {

/// One complete wrench sample, as copied out of the mailbox.
struct ForceSample {
    double   fx = 0.0;        ///< [N] as published on /wrench_raw
    double   fy = 0.0;        ///< [N]
    double   fz = 0.0;        ///< [N]
    double   tx = 0.0;        ///< [N*m] as published on /wrench_raw
    double   ty = 0.0;        ///< [N*m]
    double   tz = 0.0;        ///< [N*m]
    int64_t  t_rx_ns = 0;     ///< [ns] host receive time, std::chrono::steady_clock
    uint64_t count = 0;       ///< number of writes so far; 0 means none yet
};

class ForceMailbox {
public:
    static_assert(std::atomic<double>::is_always_lock_free,
                  "atomic<double> must be lock-free on the 1 kHz path");
    static_assert(std::atomic<int64_t>::is_always_lock_free,
                  "atomic<int64_t> must be lock-free on the 1 kHz path");
    static_assert(std::atomic<uint64_t>::is_always_lock_free,
                  "atomic<uint64_t> must be lock-free on the 1 kHz path");

    /// Writer side. Call from the single writer thread only. Never blocks.
    void write(double fx, double fy, double fz, double tx, double ty, double tz,
               int64_t t_rx_ns) noexcept {
        const uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1, std::memory_order_relaxed);          // odd: writing
        fx_.store(fx, std::memory_order_release);
        fy_.store(fy, std::memory_order_release);
        fz_.store(fz, std::memory_order_release);
        tx_.store(tx, std::memory_order_release);
        ty_.store(ty, std::memory_order_release);
        tz_.store(tz, std::memory_order_release);
        t_rx_ns_.store(t_rx_ns, std::memory_order_release);
        seq_.store(s + 2, std::memory_order_release);          // even: done
    }

    /**
     * @brief Reader side. Never blocks.
     *
     * @param out Filled only on success.
     * @return true if `out` holds one complete sample. false if nothing has
     *         been written yet, or both attempts overlapped a write; the caller
     *         keeps its previous sample in that case.
     */
    bool read(ForceSample& out) const noexcept {
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const uint64_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 == 0) return false;                         // never written
            if (s1 & 1u) continue;                             // write in progress

            ForceSample tmp;
            tmp.fx      = fx_.load(std::memory_order_acquire);
            tmp.fy      = fy_.load(std::memory_order_acquire);
            tmp.fz      = fz_.load(std::memory_order_acquire);
            tmp.tx      = tx_.load(std::memory_order_acquire);
            tmp.ty      = ty_.load(std::memory_order_acquire);
            tmp.tz      = tz_.load(std::memory_order_acquire);
            tmp.t_rx_ns = t_rx_ns_.load(std::memory_order_acquire);

            const uint64_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                tmp.count = s1 / 2;
                out = tmp;
                return true;
            }
        }
        return false;
    }

private:
    static constexpr int kMaxAttempts = 2;   // bounded: the reader never spins

    std::atomic<uint64_t> seq_{0};
    std::atomic<double>   fx_{0.0};
    std::atomic<double>   fy_{0.0};
    std::atomic<double>   fz_{0.0};
    std::atomic<double>   tx_{0.0};
    std::atomic<double>   ty_{0.0};
    std::atomic<double>   tz_{0.0};
    std::atomic<int64_t>  t_rx_ns_{0};
};

}  // namespace kinova_lowlevel
