#pragma once

/**
 * @file ForceGate.hpp
 * @brief Decides whether a force sample is fresh enough to drive the reflex.
 *
 * The mailbox keeps the last sample it received. If the sensor stream stops
 * (driver crash, network drop), that sample stays there and keeps being read.
 * A frozen reading that says "too little force" would make the reflex press
 * into the surface without end. Past the age limit the loop passes a
 * non-finite force to ControlCycle::step() instead, which holds vz at zero
 * and leaves the contact state as it was.
 *
 * Pure function, no state: the loop owns the clock and the threshold.
 */

#include <cstdint>

namespace kinova_lowlevel {

/**
 * @param have_sample true once at least one sample has arrived.
 * @param t_rx_ns     [ns] host receive time of the sample, steady clock.
 * @param t_now_ns    [ns] time of the check, same clock.
 * @param max_age_ns  [ns] oldest sample still accepted (inclusive).
 * @return true if the sample may drive the reflex. A negative age means the
 *         two timestamps are not on the same clock; it is rejected rather
 *         than read as "very fresh".
 */
inline bool forceSampleUsable(bool have_sample, int64_t t_rx_ns,
                              int64_t t_now_ns, int64_t max_age_ns) {
    if (!have_sample) return false;
    const int64_t age_ns = t_now_ns - t_rx_ns;
    return age_ns >= 0 && age_ns <= max_age_ns;
}

}  // namespace kinova_lowlevel
