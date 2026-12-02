#pragma once

/**
 * @file PhaseDetector.hpp
 * @brief Insertion phase from the contact switch and the insertion depth, debounced.
 *
 * ── PhaseDetector ────────────────────────────────────────────────────────────
 * Layer:   Below the contract (adapter), 1 kHz path; called by the runner once per
 *          cycle AFTER ControlCycle::step(), whose contact switch it reads
 * Side:    OBS only. The phase is the observation's one-hot; nothing on the action
 *          side reads it.
 * In:      in_contact = ControlCycle's contact switch (on 1.0 N, off 0.5 N);
 *          depth_m = tool_tip along TASK +z from the socket face, positive into
 *          the socket
 * Out:     Phase; contactEnteredThisCycle() for freezing the task frame
 * Units:   m, cycles (one cycle = one update() call)
 * Fails:   bad parameter -> std::invalid_argument; non-finite depth -> phase
 *          unchanged, every counter reset
 * ─────────────────────────────────────────────────────────────────────────────
 *
 * Transitions. Each needs its condition on that many CONSECUTIVE cycles; a counter
 * resets when its condition breaks, and every counter resets on a phase change:
 *   APPROACH -> CONTACT : in_contact                                 contact_on_cycles
 *   CONTACT  -> INSERT  : depth >= lead + insert_margin              insert_cycles
 *   CONTACT  -> APPROACH: !in_contact                                contact_off_cycles
 *   INSERT   -> SEATED  : depth >= seat - seat_tol                   seat_cycles
 *   INSERT   -> CONTACT : depth <  lead + insert_margin - insert_hyst insert_cycles
 *   SEATED   : absorbing.
 *
 * Why depth is measured past the lead: the longest prong enters `lead` before the
 * shortest reaches the face, so only depth beyond lead + margin means every prong
 * is in its hole.
 *
 * Why INSERT ignores the contact switch: prongs sliding freely in their holes can
 * read below the 0.5 N off threshold, and that is still an insertion.
 *
 * Why CONTACT checks INSERT before APPROACH: if both counters complete on the same
 * cycle, the depth says the prongs are in the holes, which a low force cannot undo
 * (the same reason INSERT ignores the switch).
 *
 * Why hysteresis on the INSERT exit: a depth hovering at the entry line would
 * otherwise toggle the one-hot every insert_cycles.
 */

#include <cstddef>
#include <cstdint>

namespace kinova_lowlevel {

/// Insertion phase. The enum value is the index in the observation's one-hot.
enum class Phase : uint8_t { APPROACH = 0, CONTACT = 1, INSERT = 2, SEATED = 3 };

/// One-hot width; order = enum value.
constexpr std::size_t kNumPhases = 4;

struct PhaseParams {
    double lead_m;                       ///< longest minus shortest prong [m], >= 0
    double seat_m;                       ///< longest prong length [m]
    double insert_margin_m = 0.0020;     ///< [m] past lead to enter INSERT
    double insert_hyst_m   = 0.0005;     ///< [m]; exit INSERT below lead + (margin - hyst)
    double seat_tol_m      = 0.0010;     ///< [m] short of seat that counts as SEATED
    uint32_t contact_on_cycles  = 5;
    uint32_t contact_off_cycles = 50;
    uint32_t insert_cycles      = 10;
    uint32_t seat_cycles        = 200;
};

class PhaseDetector {
public:
    /**
     * Starts in APPROACH with every counter at zero.
     * @throws std::invalid_argument on lead < 0, seat <= lead + insert_margin + seat_tol,
     *         any non-finite value, or any cycle count of 0
     */
    explicit PhaseDetector(const PhaseParams& params);

    /// One call per 1 kHz cycle. in_contact = ControlCycle's contact switch;
    /// depth_m [m] = tool_tip along TASK +z from the socket face, positive into the
    /// socket. Returns the phase after this cycle.
    Phase update(bool in_contact, double depth_m);

    Phase phase() const { return phase_; }

    /// True only on the cycle CONTACT is entered from APPROACH; triggers the task-frame
    /// freeze, so a mid-insertion INSERT -> CONTACT does not re-freeze.
    bool contactEnteredThisCycle() const { return contact_entered_; }

private:
    void enter(Phase next);
    void resetCounters();

    PhaseParams p_;
    Phase       phase_ = Phase::APPROACH;
    bool        contact_entered_ = false;
    uint32_t    on_count_     = 0;   // APPROACH: in_contact
    uint32_t    off_count_    = 0;   // CONTACT:  !in_contact
    uint32_t    insert_count_ = 0;   // CONTACT:  depth past the INSERT entry line
    uint32_t    exit_count_   = 0;   // INSERT:   depth below the INSERT exit line
    uint32_t    seat_count_   = 0;   // INSERT:   depth at the seat
};

}  // namespace kinova_lowlevel
